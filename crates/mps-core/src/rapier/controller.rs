use crate::rapier::ffi::types::{world_handle_unlocked, world_mut, world_ref};

use rapier3d::control::{
    CharacterAutostep, CharacterCollision as RapierCharacterCollision, CharacterLength,
    KinematicCharacterController,
};

use crate::rapier::error::{
    ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, clear_error,
    ffi_guard, set_error,
};
use crate::rapier::ffi::{
    Bool, CharacterCollision, CharacterControllerHandle, EffectiveCharacterMovement, Quat,
    ShapeDesc, Vec3, WorldHandle, pack_collider_handle, quat_finite, shape_desc_valid,
    shape_from_desc, vec3_finite, vec3_from_rapier, vec3_to_rapier,
};
use crate::rapier::registry::{HandleFamily, register_handle, take_handle};
use crate::rapier::terrain_gravity::terrain_gravity_acceleration;

#[derive(Default)]
pub(crate) struct CharacterControllerState {
    pub(crate) controller: KinematicCharacterController,
    pub(crate) collisions: Vec<RapierCharacterCollision>,
}

// Error-slot convention: like every other module in this crate, a successful
// call clears the thread-local slot and a failing call reports its code. The
// entries below used to leave the previous failure in place on success, so a
// caller that checked `last_error_code` after an accepted write saw a stale
// error from an earlier rejected one.

/// Creates a new character controller and returns an opaque handle to it.
///
/// # Safety
///
/// The returned pointer is owned by Rust and must be passed to
/// `character_controller_destroy` exactly once. Returns null on internal
/// failure (see `last_error_code`).
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_create() -> *mut CharacterControllerHandle {
    ffi_guard(std::ptr::null_mut(), || {
        let handle = Box::into_raw(Box::new(CharacterControllerHandle {
            inner: CharacterControllerState::default(),
        }));
        // The registry entry is what makes a second destroy detectable: without
        // it the destroy entry point would free the same box twice.
        register_handle(HandleFamily::CharacterController, handle);
        clear_error();
        handle
    })
}

/// # Safety
///
/// `controller` must be a pointer returned by `character_controller_create` (or null,
/// which is a no-op). Ownership is transferred to Rust and the pointer must not be
/// used after this call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_destroy(controller: *mut CharacterControllerHandle) {
    ffi_guard((), || {
        if controller.is_null() {
            clear_error();
            return;
        }

        // Ownership transfer. A pointer that is no longer registered was already
        // destroyed; freeing it here would be a double free.
        if !take_handle(HandleFamily::CharacterController, controller) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "character controller was already destroyed",
            );
            return;
        }

        unsafe {
            drop(Box::from_raw(controller));
        }
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_up(
    controller: *mut CharacterControllerHandle,
    up: Vec3,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if !vec3_finite(up) {
            set_error(ERR_INVALID_ARGUMENT, "up vector must be finite");
            return;
        }
        controller.inner.controller.up = vec3_to_rapier(up);
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_offset_absolute(
    controller: *mut CharacterControllerHandle,
    offset: f64,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if !offset.is_finite() || offset < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "offset must be finite and non-negative",
            );
            return;
        }
        controller.inner.controller.offset = CharacterLength::Absolute(offset);
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_offset_relative(
    controller: *mut CharacterControllerHandle,
    offset: f64,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if !offset.is_finite() || offset < 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "offset must be finite and non-negative",
            );
            return;
        }
        controller.inner.controller.offset = CharacterLength::Relative(offset);
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_slide(
    controller: *mut CharacterControllerHandle,
    slide: Bool,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        controller.inner.controller.slide = slide.0 != 0;
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_autostep(
    controller: *mut CharacterControllerHandle,
    enabled: Bool,
    max_height: f64,
    min_width: f64,
    include_dynamic_bodies: Bool,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if enabled.0 != 0
            && (!max_height.is_finite()
                || !min_width.is_finite()
                || max_height < 0.0
                || min_width < 0.0)
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "autostep dimensions must be finite and non-negative",
            );
            return;
        }
        controller.inner.controller.autostep = if enabled.0 != 0 {
            Some(CharacterAutostep {
                max_height: CharacterLength::Absolute(max_height),
                min_width: CharacterLength::Absolute(min_width),
                include_dynamic_bodies: include_dynamic_bodies.0 != 0,
            })
        } else {
            None
        };
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_snap_to_ground(
    controller: *mut CharacterControllerHandle,
    enabled: Bool,
    distance: f64,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if enabled.0 != 0 && (!distance.is_finite() || distance < 0.0) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "snap-to-ground distance must be finite and non-negative",
            );
            return;
        }
        controller.inner.controller.snap_to_ground = if enabled.0 != 0 {
            Some(CharacterLength::Absolute(distance))
        } else {
            None
        };
        clear_error();
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_set_slope_angles(
    controller: *mut CharacterControllerHandle,
    max_climb_angle: f64,
    min_slide_angle: f64,
) {
    ffi_guard((), || {
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return;
        };
        if !max_climb_angle.is_finite() || !min_slide_angle.is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "slope angles must be finite");
            return;
        }
        controller.inner.controller.max_slope_climb_angle = max_climb_angle;
        controller.inner.controller.min_slope_slide_angle = min_slide_angle;
        clear_error();
    })
}

// ---------------------------------------------------------------------------
// Read-back entries
// ---------------------------------------------------------------------------
//
// Every `KinematicCharacterController` setting had a setter but no getter, so a
// host could not prove a write had taken effect (or that a later call had not
// overwritten it). The entries below are additive: no published name, parameter
// or record layout changes, and the success path clears the thread-local error
// slot like every other accepted call in this module. They return the status
// code directly (`ERR_OK` on success) and leave the output buffer untouched on
// failure.
//
// The `world` parameter carries no controller state — the settings live in the
// `CharacterControllerHandle` — and is validated only, for the same null,
// misaligned and destroyed-handle contract every other world+controller entry
// point performs. It is reserved as well, so a future per-world character
// setting could be added without an ABI change.

/// Bit reported by [`character_controller_get_flags`]: `slide` is enabled.
const CONTROLLER_FLAG_SLIDE: u8 = 1 << 0;
/// Bit reported by [`character_controller_get_flags`]: `autostep` is enabled.
const CONTROLLER_FLAG_AUTOSTEP: u8 = 1 << 1;
/// Bit reported by [`character_controller_get_flags`]: the enabled `autostep`
/// also steps over dynamic bodies.
const CONTROLLER_FLAG_AUTOSTEP_DYNAMIC: u8 = 1 << 2;
/// Bit reported by [`character_controller_get_flags`]: `snap_to_ground` is
/// enabled.
const CONTROLLER_FLAG_SNAP_TO_GROUND: u8 = 1 << 3;

/// The stored number of a `CharacterLength`, regardless of its kind.
///
/// Whether a length is absolute or relative is reported separately:
/// [`character_controller_get_offset_kind`] answers it for the offset.
fn character_length_value(length: CharacterLength) -> f64 {
    match length {
        CharacterLength::Absolute(value) | CharacterLength::Relative(value) => value,
    }
}

/// The status a read-back entry returns after a rejected pointer: the code the
/// thread-local slot already holds.
///
/// Every failure path reports its code before asking, so a clean slot would mean
/// a failure was classified as success; `ERR_INTERNAL` is reported for that
/// impossible case instead of a misleading `ERR_OK`.
fn reported_status() -> u32 {
    match mps_formula::error::error_code() {
        ERR_OK => ERR_INTERNAL,
        code => code,
    }
}

/// Validate the `(world, controller)` pair a read-back entry takes.
///
/// The world is never dereferenced: it has no state to read here, so the shell
/// is validated without taking its gate, and `check_world` reports the null,
/// misaligned and destroyed cases. The controller is dereferenced only after
/// its null check.
///
/// # Safety
///
/// Both pointers may be any value. The returned borrow must not outlive the
/// call.
unsafe fn controller_for_read<'a>(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
) -> Result<&'a CharacterControllerHandle, u32> {
    let Some(_world) = (unsafe { world_handle_unlocked(world) }) else {
        return Err(reported_status());
    };
    let Some(controller) = (unsafe { controller.as_ref() }) else {
        set_error(ERR_NULL_POINTER, "character controller is null");
        return Err(ERR_NULL_POINTER);
    };
    Ok(controller)
}

/// Write one `Vec3` (`x`, `y`, `z`) into the caller's buffer.
///
/// # Safety
///
/// `out` must point to a writable, aligned `Vec3`, or be null (reported without
/// a write).
unsafe fn write_vec3_out(out: *mut Vec3, value: Vec3) -> Result<(), u32> {
    if out.is_null() {
        set_error(ERR_NULL_POINTER, "output buffer is null");
        return Err(ERR_NULL_POINTER);
    }
    unsafe { *out = value };
    Ok(())
}

/// Write `values` into the caller's `f64` buffer, in order.
///
/// # Safety
///
/// `out` must point to at least `values.len()` writable, aligned `f64`s, or be
/// null (reported without a write).
unsafe fn write_f64_out(out: *mut f64, values: &[f64]) -> Result<(), u32> {
    if out.is_null() {
        set_error(ERR_NULL_POINTER, "output buffer is null");
        return Err(ERR_NULL_POINTER);
    }
    for (index, value) in values.iter().enumerate() {
        unsafe { *out.add(index) = *value };
    }
    Ok(())
}

/// Read back the controller's up vector.
///
/// Writes three `f64`s (`x`, `y`, `z`) into `out` and returns `ERR_OK`, or
/// returns a non-zero code without touching the buffer (null world, controller
/// or `out`).
///
/// # Safety
///
/// `out` must point to a writable `Vec3`; `world` / `controller` must be null or
/// live handles (see the module's read-back note).
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_up(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
    out: *mut Vec3,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(code) => return code,
        };
        let up = vec3_from_rapier(controller.inner.controller.up);
        if let Err(code) = unsafe { write_vec3_out(out, up) } {
            return code;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back the controller's offset distance.
///
/// Writes the stored number (`f64`) — see
/// [`character_controller_get_offset_kind`] for whether it is an absolute
/// distance or a fraction of the character shape — and returns `ERR_OK`, or a
/// non-zero code without touching the buffer.
///
/// # Safety
///
/// `out` must point to one writable `f64`; `world` / `controller` must be null
/// or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_offset(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(code) => return code,
        };
        let offset = character_length_value(controller.inner.controller.offset);
        if let Err(code) = unsafe { write_f64_out(out, &[offset]) } {
            return code;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back whether the offset read by `character_controller_get_offset` is
/// absolute or relative.
///
/// Returns `0` for `CharacterLength::Absolute` and `1` for
/// `CharacterLength::Relative`. On failure `0` is returned and the error slot
/// holds the code (`last_error_code`), which is what distinguishes a rejected
/// call from an absolute offset; the null-world, null-controller and stale-world
/// cases are all reported that way.
///
/// # Safety
///
/// `world` / `controller` must be null or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_offset_kind(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
) -> u8 {
    ffi_guard(0, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(_) => return 0,
        };
        let kind = match controller.inner.controller.offset {
            CharacterLength::Absolute(_) => 0,
            CharacterLength::Relative(_) => 1,
        };
        clear_error();
        kind
    })
}

/// Read back whether the character slides along walls.
///
/// Returns `1` when enabled and `0` when disabled. On failure `0` is returned
/// and the error slot holds the code.
///
/// # Safety
///
/// `world` / `controller` must be null or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_slide(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
) -> u8 {
    ffi_guard(0, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(_) => return 0,
        };
        let slide = controller.inner.controller.slide;
        clear_error();
        slide as u8
    })
}

/// Read back the autostep geometry.
///
/// Writes two `f64`s into `out`: `out[0]` is `max_height`, `out[1]` is
/// `min_width`, both as stored (absolute metres or a shape fraction — the
/// controller keeps only the number, as the setter takes only a number). When
/// autostep is disabled both slots are written as `0.0`; whether it is enabled,
/// and whether it also steps over dynamic bodies, is reported by
/// [`character_controller_get_flags`]. Returns `ERR_OK`, or a non-zero code
/// without touching the buffer.
///
/// # Safety
///
/// `out` must point to two writable `f64`s; `world` / `controller` must be null
/// or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_autostep(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(code) => return code,
        };
        let (max_height, min_width) = match controller.inner.controller.autostep {
            Some(autostep) => (
                character_length_value(autostep.max_height),
                character_length_value(autostep.min_width),
            ),
            None => (0.0, 0.0),
        };
        if let Err(code) = unsafe { write_f64_out(out, &[max_height, min_width]) } {
            return code;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back the snap-to-ground setting.
///
/// Writes two `f64`s into `out`: `out[0]` is the stored distance and `out[1]` is
/// reserved and always written as `0.0` — this controller has no snap angle
/// (the setter takes only a distance), and whether snapping is enabled is
/// reported by [`character_controller_get_flags`]. When snapping is disabled
/// both slots are `0.0`. Returns `ERR_OK`, or a non-zero code without touching
/// the buffer.
///
/// # Safety
///
/// `out` must point to two writable `f64`s; `world` / `controller` must be null
/// or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_snap_to_ground(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(code) => return code,
        };
        let distance = match controller.inner.controller.snap_to_ground {
            Some(length) => character_length_value(length),
            None => 0.0,
        };
        if let Err(code) = unsafe { write_f64_out(out, &[distance, 0.0]) } {
            return code;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back the slope angles, in radians.
///
/// Writes two `f64`s into `out`: `out[0]` is `max_slope_climb_angle`,
/// `out[1]` is `min_slope_slide_angle`. Returns `ERR_OK`, or a non-zero code
/// without touching the buffer.
///
/// # Safety
///
/// `out` must point to two writable `f64`s; `world` / `controller` must be null
/// or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_slope_angles(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_INTERNAL, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(code) => return code,
        };
        let max_climb = controller.inner.controller.max_slope_climb_angle;
        let min_slide = controller.inner.controller.min_slope_slide_angle;
        if let Err(code) = unsafe { write_f64_out(out, &[max_climb, min_slide]) } {
            return code;
        }
        clear_error();
        ERR_OK
    })
}

/// Read back the boolean settings as a bit mask.
///
/// Bit layout (`1` = enabled, `0` = disabled):
///
/// * `0x01` — `slide`;
/// * `0x02` — `autostep` is enabled;
/// * `0x04` — the enabled `autostep` also steps over dynamic bodies (`0` while
///   autostep is disabled);
/// * `0x08` — `snap_to_ground` is enabled.
///
/// This is the companion the numeric getters do not cover: `autostep` and
/// `snap_to_ground` are optional in the controller, and their two-slot read-backs
/// carry only the numbers. On failure `0` is returned and the error slot holds
/// the code.
///
/// # Safety
///
/// `world` / `controller` must be null or live handles.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_flags(
    world: *const WorldHandle,
    controller: *const CharacterControllerHandle,
) -> u8 {
    ffi_guard(0, || {
        let controller = match unsafe { controller_for_read(world, controller) } {
            Ok(controller) => controller,
            Err(_) => return 0,
        };
        let inner = &controller.inner.controller;
        let mut flags = 0u8;
        if inner.slide {
            flags |= CONTROLLER_FLAG_SLIDE;
        }
        if let Some(autostep) = inner.autostep {
            flags |= CONTROLLER_FLAG_AUTOSTEP;
            if autostep.include_dynamic_bodies {
                flags |= CONTROLLER_FLAG_AUTOSTEP_DYNAMIC;
            }
        }
        if inner.snap_to_ground.is_some() {
            flags |= CONTROLLER_FLAG_SNAP_TO_GROUND;
        }
        clear_error();
        flags
    })
}

/// # Safety
///
/// `world` must be a valid world pointer and `controller` a valid pointer returned by
/// `character_controller_create`; both must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_move_shape(
    world: *const WorldHandle,
    controller: *mut CharacterControllerHandle,
    dt: f64,
    shape_desc: ShapeDesc,
    translation: Vec3,
    rotation: Quat,
    desired_translation: Vec3,
) -> EffectiveCharacterMovement {
    ffi_guard(EffectiveCharacterMovement::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return EffectiveCharacterMovement::default();
        };
        // move_shape mutates the rigid bodies inside the world, so the write lock and queries must exclude each other.
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return EffectiveCharacterMovement::default();
        };
        if !dt.is_finite()
            || dt <= 0.0
            || !shape_desc_valid(shape_desc)
            || !vec3_finite(translation)
            || !quat_finite(rotation)
            || !vec3_finite(desired_translation)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid move_shape arguments");
            return EffectiveCharacterMovement::default();
        }

        let query = world.inner.broad_phase.as_query_pipeline(
            world.inner.narrow_phase.query_dispatcher(),
            &world.inner.bodies,
            &world.inner.colliders,
            rapier3d::prelude::QueryFilter::default(),
        );
        let shape = shape_from_desc(shape_desc);
        controller.inner.collisions.clear();
        let movement = controller.inner.controller.move_shape(
            dt,
            &query,
            shape.as_ref(),
            &crate::rapier::ffi::isometry_from_parts(translation, rotation),
            vec3_to_rapier(desired_translation),
            |collision| controller.inner.collisions.push(collision),
        );

        clear_error();
        EffectiveCharacterMovement {
            translation: vec3_from_rapier(movement.translation),
            grounded: movement.grounded.into(),
            is_sliding_down_slope: movement.is_sliding_down_slope.into(),
        }
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_collision_count(
    controller: *const CharacterControllerHandle,
) -> u32 {
    ffi_guard(0, || {
        let Some(controller) = (unsafe { controller.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return 0;
        };

        let count = controller.inner.collisions.len() as u32;
        clear_error();
        count
    })
}

/// # Safety
///
/// `controller` must be a valid pointer returned by `character_controller_create`
/// and must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_get_collision(
    controller: *const CharacterControllerHandle,
    index: u32,
) -> CharacterCollision {
    ffi_guard(CharacterCollision::default(), || {
        let Some(controller) = (unsafe { controller.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return CharacterCollision::default();
        };
        let Some(collision) = controller.inner.collisions.get(index as usize) else {
            set_error(ERR_NOT_FOUND, "collision index out of range");
            return CharacterCollision::default();
        };

        clear_error();
        CharacterCollision {
            collider: pack_collider_handle(collision.handle),
            character_translation: vec3_from_rapier(collision.character_pos.translation),
            translation_applied: vec3_from_rapier(collision.translation_applied),
            translation_remaining: vec3_from_rapier(collision.translation_remaining),
            world_witness1: vec3_from_rapier(collision.hit.witness1),
            world_witness2: vec3_from_rapier(collision.hit.witness2),
            normal1: vec3_from_rapier(collision.hit.normal1),
            normal2: vec3_from_rapier(collision.hit.normal2),
            time_of_impact: collision.hit.time_of_impact,
        }
    })
}

/// # Safety
///
/// `world` must be a valid world pointer and `controller` a valid pointer returned by
/// `character_controller_create`; both must remain alive for the duration of the call.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_solve_impulses(
    world: *mut WorldHandle,
    controller: *mut CharacterControllerHandle,
    dt: f64,
    shape_desc: ShapeDesc,
    character_mass: f64,
) -> Bool {
    ffi_guard(Bool::FALSE, || {
        let Some((_world_lock, world)) = (unsafe { world_mut(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return Bool::FALSE;
        };
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return Bool::FALSE;
        };
        if !dt.is_finite()
            || dt <= 0.0
            || !character_mass.is_finite()
            || character_mass < 0.0
            || !shape_desc_valid(shape_desc)
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid solve_impulses arguments");
            return Bool::FALSE;
        }

        let shape = shape_from_desc(shape_desc);
        let query = world.inner.broad_phase.as_query_pipeline_mut(
            world.inner.narrow_phase.query_dispatcher(),
            &mut world.inner.bodies,
            &mut world.inner.colliders,
            rapier3d::prelude::QueryFilter::default(),
        );

        controller
            .inner
            .controller
            .solve_character_collision_impulses(
                dt,
                &mut { query },
                shape.as_ref(),
                character_mass,
                controller.inner.collisions.iter(),
            );
        clear_error();
        Bool::TRUE
    })
}

/// # Safety
///
/// `world` must be a valid world pointer and `controller` a valid pointer returned by
/// `character_controller_create`; both must remain alive for the duration of the call.
///
/// Like [`character_controller_move_shape`] but additionally samples the world's
/// registered terrain gravity (polyhedron / DEM / lunar-mascon) at the character's
/// current `translation` and folds the resulting free-fall displacement
/// (`½·a·dt²`, directed along the local terrain-gravity acceleration `a`) into the
/// desired translation.  This lets a kinematic character fall toward and stand on an
/// irregular small-body surface instead of floating.  When no terrain-gravity law is
/// registered the call is identical to `character_controller_move_shape`.
#[unsafe(no_mangle)]
pub extern "C" fn character_controller_move_shape_with_terrain(
    world: *const WorldHandle,
    controller: *mut CharacterControllerHandle,
    dt: f64,
    shape_desc: ShapeDesc,
    translation: Vec3,
    rotation: Quat,
    desired_translation: Vec3,
) -> EffectiveCharacterMovement {
    ffi_guard(EffectiveCharacterMovement::default(), || {
        let Some((_world_lock, world)) = (unsafe { world_ref(world) }) else {
            set_error(ERR_NULL_POINTER, "world is null");
            return EffectiveCharacterMovement::default();
        };
        let Some(controller) = (unsafe { controller.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "character controller is null");
            return EffectiveCharacterMovement::default();
        };
        if !dt.is_finite()
            || dt <= 0.0
            || !shape_desc_valid(shape_desc)
            || !vec3_finite(translation)
            || !quat_finite(rotation)
            || !vec3_finite(desired_translation)
        {
            set_error(
                ERR_INVALID_ARGUMENT,
                "invalid move_shape_with_terrain arguments",
            );
            return EffectiveCharacterMovement::default();
        }

        // Sample the world's terrain gravity at the character's current position and
        // add the corresponding free-fall displacement to the desired translation.
        let mut desired = vec3_to_rapier(desired_translation);
        if let Some(source) = &world.inner.terrain_gravity_source {
            let accel = terrain_gravity_acceleration(source, translation);
            desired += vec3_to_rapier(accel) * (0.5 * dt * dt);
        }

        let query = world.inner.broad_phase.as_query_pipeline(
            world.inner.narrow_phase.query_dispatcher(),
            &world.inner.bodies,
            &world.inner.colliders,
            rapier3d::prelude::QueryFilter::default(),
        );
        let shape = shape_from_desc(shape_desc);
        controller.inner.collisions.clear();
        let movement = controller.inner.controller.move_shape(
            dt,
            &query,
            shape.as_ref(),
            &crate::rapier::ffi::isometry_from_parts(translation, rotation),
            desired,
            |collision| controller.inner.collisions.push(collision),
        );

        clear_error();
        EffectiveCharacterMovement {
            translation: vec3_from_rapier(movement.translation),
            grounded: movement.grounded.into(),
            is_sliding_down_slope: movement.is_sliding_down_slope.into(),
        }
    })
}
