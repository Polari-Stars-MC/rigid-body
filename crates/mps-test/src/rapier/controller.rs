#[cfg(test)]
mod tests {
    use mps_core::rapier::controller::*;
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, last_error_clear,
        last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::ffi::{BodyStatus, RigidBodyHandleRaw, ShapeDesc, ShapeType};
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, world_insert_rigid_body,
    };
    use mps_core::rapier::world::{world_create, world_destroy};

    fn make_world() -> *mut WorldHandle {
        world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        })
    }

    fn make_dynamic_body(world: *mut WorldHandle) -> RigidBodyHandleRaw {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        handle
    }

    fn cuboid_shape(hx: f64, hy: f64, hz: f64) -> ShapeDesc {
        ShapeDesc {
            shape_type: ShapeType::Cuboid as u32,
            a: hx,
            b: hy,
            c: hz,
            d: 0.0,
        }
    }

    /// Asserts that `controller` is still a live, usable handle: it answers a
    /// query and that query reports no error.
    ///
    /// The controller entries clear the thread-local error slot on success, so
    /// every test here clears the slot before a call whose success it asserts;
    /// the slot then proves "this call raised no error". The settings themselves
    /// are readable through the `character_controller_get_*` entries (see the
    /// read-back section at the bottom of this file), so a live handle can also
    /// be proven by reading a setting back.
    fn assert_controller_usable(controller: *mut CharacterControllerHandle) {
        last_error_clear();
        assert_eq!(
            character_controller_collision_count(controller),
            0,
            "a controller that recorded no movement must report no collisions"
        );
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "querying a live controller must not report an error"
        );
    }

    /// Reads the up vector back, panicking when the read is rejected.
    fn read_up(world: *const WorldHandle, controller: *const CharacterControllerHandle) -> Vec3 {
        let mut up = Vec3 {
            x: f64::NAN,
            y: f64::NAN,
            z: f64::NAN,
        };
        assert_eq!(
            character_controller_get_up(world, controller, &mut up),
            ERR_OK,
            "reading a setting of a live controller must succeed"
        );
        up
    }

    /// Reads the autostep pair back, panicking when the read is rejected.
    fn read_autostep(
        world: *const WorldHandle,
        controller: *const CharacterControllerHandle,
    ) -> [f64; 2] {
        let mut out = [f64::NAN; 2];
        assert_eq!(
            character_controller_get_autostep(world, controller, out.as_mut_ptr()),
            ERR_OK
        );
        out
    }

    /// Reads the snap-to-ground pair back, panicking when the read is rejected.
    fn read_snap_to_ground(
        world: *const WorldHandle,
        controller: *const CharacterControllerHandle,
    ) -> [f64; 2] {
        let mut out = [f64::NAN; 2];
        assert_eq!(
            character_controller_get_snap_to_ground(world, controller, out.as_mut_ptr()),
            ERR_OK
        );
        out
    }

    /// Reads the slope-angle pair back, panicking when the read is rejected.
    fn read_slope_angles(
        world: *const WorldHandle,
        controller: *const CharacterControllerHandle,
    ) -> [f64; 2] {
        let mut out = [f64::NAN; 2];
        assert_eq!(
            character_controller_get_slope_angles(world, controller, out.as_mut_ptr()),
            ERR_OK
        );
        out
    }

    // ---- create / destroy ----

    #[test]
    fn create_and_destroy() {
        last_error_clear();
        let c = character_controller_create();
        assert!(!c.is_null());
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn destroy_null_is_noop() {
        last_error_clear();
        character_controller_destroy(std::ptr::null_mut());
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "destroying a null controller must not report an error"
        );
    }

    /// A second destroy of the same controller used to free the box twice. The
    /// registry take now rejects it before the pointer is dereferenced or freed.
    #[test]
    fn destroy_rejects_a_second_call() {
        let c = character_controller_create();
        assert!(!c.is_null());
        character_controller_destroy(c);
        assert_eq!(last_error_code(), ERR_OK);

        last_error_clear();
        character_controller_destroy(c);
        assert_eq!(
            last_error_code(),
            ERR_INVALID_ARGUMENT,
            "a handle that was already freed must be rejected, not freed again"
        );
    }

    // ---- set_up ----

    #[test]
    fn set_up_rejects_null() {
        last_error_clear();
        character_controller_set_up(
            std::ptr::null_mut(),
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn set_up_rejects_nan() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_up(
            c,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // An accepted up vector also clears the stale error of the rejected one.
        character_controller_set_up(
            c,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "an accepted up vector must clear the stale rejection"
        );
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    // ---- set_offset ----

    #[test]
    fn set_offset_absolute() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_offset_absolute(c, 0.5);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_offset_absolute_rejects_negative() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_offset_absolute(c, -0.1);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // A non-negative offset is accepted afterwards and clears the stale error.
        character_controller_set_offset_absolute(c, 0.25);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "an accepted offset must clear the stale rejection"
        );
        character_controller_destroy(c);
    }

    #[test]
    fn set_offset_relative() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_offset_relative(c, 0.2);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_offset_relative_rejects_negative() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_offset_relative(c, -0.1);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        character_controller_set_offset_relative(c, 0.25);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "an accepted offset must clear the stale rejection"
        );
        character_controller_destroy(c);
    }

    // ---- set_slide ----

    #[test]
    fn set_slide() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_slide(c, Bool::TRUE);
        assert_eq!(last_error_code(), ERR_OK);
        character_controller_set_slide(c, Bool::FALSE);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    // ---- set_autostep ----

    #[test]
    fn set_autostep_enabled() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_autostep(c, Bool::TRUE, 0.5, 0.2, Bool::FALSE);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_autostep_disabled() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_autostep(c, Bool::FALSE, 0.5, 0.2, Bool::FALSE);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_autostep_rejects_negative_height() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_autostep(c, Bool::TRUE, -0.5, 0.2, Bool::FALSE);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Autostep is only validated while it is enabled, so disabling it with
        // the same dimensions must go through and clear the stale error.
        character_controller_set_autostep(c, Bool::FALSE, -0.5, 0.2, Bool::FALSE);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "a disabled autostep must clear the stale rejection"
        );
        character_controller_destroy(c);
    }

    // ---- set_snap_to_ground ----

    #[test]
    fn set_snap_to_ground() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_snap_to_ground(c, Bool::TRUE, 0.3);
        assert_eq!(last_error_code(), ERR_OK);
        character_controller_set_snap_to_ground(c, Bool::FALSE, 0.0);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_snap_to_ground_rejects_negative() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_snap_to_ground(c, Bool::TRUE, -0.3);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Turning the feature off skips the distance validation.
        character_controller_set_snap_to_ground(c, Bool::FALSE, -0.3);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "a disabled snap-to-ground must clear the stale rejection"
        );
        character_controller_destroy(c);
    }

    // ---- set_slope_angles ----

    #[test]
    fn set_slope_angles() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_slope_angles(c, 0.8, 0.3);
        assert_eq!(last_error_code(), ERR_OK);
        assert_controller_usable(c);
        character_controller_destroy(c);
    }

    #[test]
    fn set_slope_angles_rejects_nan() {
        let c = character_controller_create();
        last_error_clear();
        character_controller_set_slope_angles(c, f64::NAN, 0.3);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // A finite pair is accepted afterwards and clears the stale error.
        character_controller_set_slope_angles(c, 0.8, 0.3);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "accepted slope angles must clear the stale rejection"
        );
        character_controller_destroy(c);
    }

    // ---- move_shape ----

    #[test]
    fn move_shape_rejects_null_world() {
        let c = character_controller_create();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        let result = character_controller_move_shape(
            std::ptr::null(),
            c,
            1.0 / 60.0,
            shape,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        );
        assert_eq!(result.translation.x, 0.0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        character_controller_destroy(c);
    }

    #[test]
    fn move_shape_rejects_null_controller() {
        let world = make_world();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        let result = character_controller_move_shape(
            world,
            std::ptr::null_mut(),
            1.0 / 60.0,
            shape,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        );
        assert_eq!(result.translation.x, 0.0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    #[test]
    fn move_shape_with_no_colliders() {
        let world = make_world();
        make_dynamic_body(world); // ensure world is non-empty but no colliders
        let c = character_controller_create();
        character_controller_set_up(
            c,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        let result = character_controller_move_shape(
            world,
            c,
            1.0 / 60.0,
            shape,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // translation applied should be close to desired (no obstacles)
        assert!((result.translation.x - 1.0).abs() < 0.1);
        assert_eq!(last_error_code(), ERR_OK);
        // A clear path also means no collision was recorded.
        assert_eq!(character_controller_collision_count(c), 0);
        character_controller_destroy(c);
        world_destroy(world);
    }

    #[test]
    fn move_shape_rejects_invalid_dt() {
        let world = make_world();
        let c = character_controller_create();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        let result = character_controller_move_shape(
            world,
            c,
            0.0, // invalid dt
            shape,
            Vec3::default(),
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(result.translation.x, 0.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        character_controller_destroy(c);
        world_destroy(world);
    }

    // ---- collision_count ----

    #[test]
    fn collision_count_rejects_null() {
        last_error_clear();
        assert_eq!(character_controller_collision_count(std::ptr::null()), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    // ---- get_collision ----

    #[test]
    fn get_collision_rejects_null() {
        last_error_clear();
        let col = character_controller_get_collision(std::ptr::null(), 0);
        assert_eq!(col.collider, 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn get_collision_reports_not_found_for_an_empty_result() {
        let world = make_world();
        let c = character_controller_create();
        character_controller_set_up(
            c,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        let result = character_controller_move_shape(
            world,
            c,
            1.0 / 60.0,
            cuboid_shape(0.5, 1.0, 0.5),
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // The empty world recorded no collision, so index 0 is out of range.
        assert!((result.translation.x - 1.0).abs() < 0.1);
        assert_eq!(character_controller_collision_count(c), 0);
        let col = character_controller_get_collision(c, 0);
        assert_eq!(col.collider, 0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        character_controller_destroy(c);
        world_destroy(world);
    }

    // ---- solve_impulses ----

    #[test]
    fn solve_impulses_rejects_null_world() {
        let c = character_controller_create();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        assert_eq!(
            character_controller_solve_impulses(std::ptr::null_mut(), c, 1.0 / 60.0, shape, 70.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        character_controller_destroy(c);
    }

    #[test]
    fn solve_impulses_rejects_invalid_dt() {
        let world = make_world();
        let c = character_controller_create();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        assert_eq!(
            character_controller_solve_impulses(world, c, 0.0, shape, 70.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // The controller stays usable after the rejection.
        assert_controller_usable(c);
        character_controller_destroy(c);
        world_destroy(world);
    }

    #[test]
    fn solve_impulses_rejects_negative_mass() {
        let world = make_world();
        let c = character_controller_create();
        let shape = cuboid_shape(0.5, 1.0, 0.5);
        last_error_clear();
        assert_eq!(
            character_controller_solve_impulses(world, c, 1.0 / 60.0, shape, -1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // A non-negative mass is accepted: there are no collisions to solve, so
        // the call succeeds without changing anything and clears the stale error.
        assert_eq!(
            character_controller_solve_impulses(world, c, 1.0 / 60.0, shape, 70.0),
            Bool::TRUE
        );
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "an accepted mass must clear the stale rejection"
        );
        character_controller_destroy(c);
        world_destroy(world);
    }

    // ---- read-back entries ----

    #[test]
    fn read_back_rejects_null_world() {
        let c = character_controller_create();
        let mut up = Vec3 {
            x: 7.0,
            y: 7.0,
            z: 7.0,
        };
        last_error_clear();
        assert_eq!(
            character_controller_get_up(std::ptr::null(), c, &mut up),
            ERR_NULL_POINTER
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        assert_eq!(
            (up.x, up.y, up.z),
            (7.0, 7.0, 7.0),
            "a rejected read must not touch the output buffer"
        );

        // The u8 entries answer 0 and leave the reason in the error slot.
        last_error_clear();
        assert_eq!(character_controller_get_slide(std::ptr::null(), c), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(character_controller_get_offset_kind(std::ptr::null(), c), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(character_controller_get_flags(std::ptr::null(), c), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        character_controller_destroy(c);
    }

    #[test]
    fn read_back_rejects_null_controller() {
        let world = make_world();
        let mut up = Vec3::default();
        last_error_clear();
        assert_eq!(
            character_controller_get_up(world, std::ptr::null(), &mut up),
            ERR_NULL_POINTER
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(character_controller_get_slide(world, std::ptr::null()), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    #[test]
    fn read_back_rejects_null_output_buffer() {
        let world = make_world();
        let c = character_controller_create();
        last_error_clear();
        assert_eq!(
            character_controller_get_up(world, c, std::ptr::null_mut()),
            ERR_NULL_POINTER
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(
            character_controller_get_offset(world, c, std::ptr::null_mut()),
            ERR_NULL_POINTER
        );
        last_error_clear();
        assert_eq!(
            character_controller_get_autostep(world, c, std::ptr::null_mut()),
            ERR_NULL_POINTER
        );
        last_error_clear();
        assert_eq!(
            character_controller_get_snap_to_ground(world, c, std::ptr::null_mut()),
            ERR_NULL_POINTER
        );
        last_error_clear();
        assert_eq!(
            character_controller_get_slope_angles(world, c, std::ptr::null_mut()),
            ERR_NULL_POINTER
        );
        character_controller_destroy(c);
        world_destroy(world);
    }

    /// A fresh controller reports the `KinematicCharacterController` defaults:
    /// up = +Y, offset = relative 0.01, slide on, autostep off, snap-to-ground
    /// relative 0.2 and both slope angles at 45 degrees.
    #[test]
    fn read_back_reports_the_controller_defaults() {
        let world = make_world();
        let c = character_controller_create();

        let up = read_up(world, c);
        assert_eq!((up.x, up.y, up.z), (0.0, 1.0, 0.0));
        assert_eq!(last_error_code(), ERR_OK);

        let mut offset = f64::NAN;
        assert_eq!(
            character_controller_get_offset(world, c, &mut offset),
            ERR_OK
        );
        assert!((offset - 0.01).abs() < 1e-12);
        assert_eq!(
            character_controller_get_offset_kind(world, c),
            1,
            "the default offset is a fraction of the character shape"
        );

        assert_eq!(character_controller_get_slide(world, c), 1);
        assert_eq!(read_autostep(world, c), [0.0, 0.0]);
        assert_eq!(read_snap_to_ground(world, c), [0.2, 0.0]);
        let slope = read_slope_angles(world, c);
        let quarter_pi = std::f64::consts::FRAC_PI_4;
        assert!((slope[0] - quarter_pi).abs() < 1e-12);
        assert!((slope[1] - quarter_pi).abs() < 1e-12);

        // 0x01 = slide, 0x08 = snap-to-ground; autostep is off by default.
        assert_eq!(
            character_controller_get_flags(world, c),
            0x01 | 0x08,
            "a fresh controller must report slide and snap-to-ground only"
        );
        assert_eq!(last_error_code(), ERR_OK);

        character_controller_destroy(c);
        world_destroy(world);
    }

    /// Every accepted setter is observable through its getter.
    #[test]
    fn read_back_reflects_accepted_writes() {
        let world = make_world();
        let c = character_controller_create();

        character_controller_set_up(
            c,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        );
        let up = read_up(world, c);
        assert_eq!((up.x, up.y, up.z), (0.0, 0.0, 1.0));

        character_controller_set_offset_absolute(c, 0.25);
        let mut offset = f64::NAN;
        assert_eq!(
            character_controller_get_offset(world, c, &mut offset),
            ERR_OK
        );
        assert!((offset - 0.25).abs() < 1e-12);
        assert_eq!(character_controller_get_offset_kind(world, c), 0);

        character_controller_set_offset_relative(c, 0.5);
        assert_eq!(
            character_controller_get_offset(world, c, &mut offset),
            ERR_OK
        );
        assert!((offset - 0.5).abs() < 1e-12);
        assert_eq!(character_controller_get_offset_kind(world, c), 1);

        character_controller_set_slide(c, Bool::FALSE);
        assert_eq!(character_controller_get_slide(world, c), 0);
        assert_eq!(
            character_controller_get_flags(world, c) & 0x01,
            0,
            "the slide flag must follow the stored setting"
        );
        character_controller_set_slide(c, Bool::TRUE);
        assert_eq!(character_controller_get_slide(world, c), 1);

        character_controller_set_autostep(c, Bool::TRUE, 0.4, 0.3, Bool::TRUE);
        assert_eq!(read_autostep(world, c), [0.4, 0.3]);
        assert_eq!(
            character_controller_get_flags(world, c) & (0x02 | 0x04),
            0x02 | 0x04
        );
        character_controller_set_autostep(c, Bool::FALSE, 0.4, 0.3, Bool::TRUE);
        assert_eq!(
            read_autostep(world, c),
            [0.0, 0.0],
            "a disabled autostep keeps no geometry"
        );
        assert_eq!(character_controller_get_flags(world, c) & (0x02 | 0x04), 0);

        character_controller_set_snap_to_ground(c, Bool::TRUE, 0.35);
        let snap = read_snap_to_ground(world, c);
        assert!((snap[0] - 0.35).abs() < 1e-12);
        assert_eq!(snap[1], 0.0, "the second slot is reserved and always zero");
        assert_eq!(character_controller_get_flags(world, c) & 0x08, 0x08);
        character_controller_set_snap_to_ground(c, Bool::FALSE, 0.0);
        assert_eq!(read_snap_to_ground(world, c), [0.0, 0.0]);
        assert_eq!(character_controller_get_flags(world, c) & 0x08, 0);

        character_controller_set_slope_angles(c, 0.8, 0.3);
        let slope = read_slope_angles(world, c);
        assert!((slope[0] - 0.8).abs() < 1e-12);
        assert!((slope[1] - 0.3).abs() < 1e-12);

        assert_eq!(last_error_code(), ERR_OK);
        character_controller_destroy(c);
        world_destroy(world);
    }

    /// A successful read clears the stale error of an earlier rejected call.
    #[test]
    fn read_back_clears_a_stale_error() {
        let world = make_world();
        let c = character_controller_create();
        character_controller_set_slope_angles(c, f64::NAN, 0.3);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        let _ = read_up(world, c);
        assert_eq!(
            last_error_code(),
            ERR_OK,
            "an accepted read must clear the stale rejection"
        );
        character_controller_destroy(c);
        world_destroy(world);
    }
}
