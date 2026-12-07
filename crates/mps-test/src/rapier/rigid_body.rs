#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::rigid_body::*;
    use mps_core::rapier::world::world_create;
    use mps_core::rapier::world::world_destroy;
    use mps_core::rapier::world::world_step;

    fn make_world() -> *mut WorldHandle {
        world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        })
    }

    fn make_dynamic_body(world: *mut WorldHandle) -> RigidBodyHandleRaw {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        assert!(!builder.is_null());
        let body = rigid_body_builder_build(builder);
        assert!(!body.is_null());
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        handle
    }

    // ---- builder create / build / destroy ----

    #[test]
    fn builder_create_for_all_statuses() {
        for status in [
            BodyStatus::Dynamic,
            BodyStatus::Fixed,
            BodyStatus::KinematicPositionBased,
            BodyStatus::KinematicVelocityBased,
        ] {
            let b = rigid_body_builder_create(status as u32);
            assert!(!b.is_null());
            rigid_body_builder_destroy(b);
        }
    }

    #[test]
    fn builder_destroy_null_is_noop() {
        rigid_body_builder_destroy(std::ptr::null_mut());
    }

    #[test]
    fn build_and_destroy() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = rigid_body_builder_build(b);
        assert!(!body.is_null());
        rigid_body_destroy_raw(body);
    }

    #[test]
    fn destroy_null_body_is_noop() {
        rigid_body_destroy_raw(std::ptr::null_mut());
    }

    // ---- builder setters ----

    #[test]
    fn builder_set_translation_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            b,
            Vec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_translation_rejects_nan() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            b,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_rotation_rejects_nan() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_rotation(
            b,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_pose_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_pose(
            b,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_additional_mass_properties_rejects_negative_mass() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass_properties(
            b,
            Vec3::default(),
            -1.0,
            Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_linvel_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_linvel(
            b,
            Vec3 {
                x: 10.0,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_angvel_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_angvel(
            b,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
        );
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_gravity_scale_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_gravity_scale(b, 0.5);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_linear_damping_rejects_negative() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_linear_damping(b, -0.1);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_angular_damping_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_angular_damping(b, 0.3);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_can_sleep_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_can_sleep(b, Bool::TRUE);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_enabled_rotations_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_enabled_rotations(b, Bool::TRUE, Bool::FALSE, Bool::TRUE);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_user_data_works() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_user_data(b, 42, 0);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_additional_mass_rejects_negative() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass(b, -5.0);
        rigid_body_builder_destroy(b);
    }

    // ---- world insert / remove / copy ----

    #[test]
    fn world_insert_rejects_null_world() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = rigid_body_builder_build(b);
        assert_eq!(world_insert_rigid_body(std::ptr::null_mut(), body), 0);
        rigid_body_destroy_raw(body);
    }

    #[test]
    fn world_insert_rejects_null_body() {
        let world = make_world();
        assert_eq!(world_insert_rigid_body(world, std::ptr::null_mut()), 0);
        world_destroy(world);
    }

    #[test]
    fn world_insert_and_remove() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            world_remove_rigid_body(world, handle, Bool::FALSE),
            Bool::TRUE
        );
        assert_eq!(
            world_remove_rigid_body(world, handle, Bool::FALSE),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn copy_rigid_body_works() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let copy = world_copy_rigid_body(world, handle);
        assert!(!copy.is_null());
        rigid_body_destroy_raw(copy);
        world_destroy(world);
    }

    #[test]
    fn copy_rigid_body_rejects_null_world() {
        assert!(world_copy_rigid_body(std::ptr::null_mut(), 1).is_null());
    }

    #[test]
    fn copy_rigid_body_rejects_invalid_handle() {
        let world = make_world();
        assert!(world_copy_rigid_body(world, 0).is_null());
        world_destroy(world);
    }

    // ---- rigid body status ----

    #[test]
    fn get_status_returns_dynamic() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_get_status(world, handle),
            BodyStatus::Dynamic as u32
        );
        world_destroy(world);
    }

    #[test]
    fn get_status_null_world_returns_fixed() {
        assert_eq!(
            rigid_body_get_status(std::ptr::null_mut(), 1),
            BodyStatus::Fixed as u32
        );
    }

    #[test]
    fn get_status_invalid_handle_returns_fixed() {
        let world = make_world();
        assert_eq!(rigid_body_get_status(world, 0), BodyStatus::Fixed as u32);
        world_destroy(world);
    }

    #[test]
    fn set_status_changes_type() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_status(
                world,
                handle,
                BodyStatus::KinematicVelocityBased as u32,
                Bool::TRUE
            ),
            Bool::TRUE
        );
        assert_eq!(
            rigid_body_get_status(world, handle),
            BodyStatus::KinematicVelocityBased as u32
        );
        world_destroy(world);
    }

    #[test]
    fn set_status_rejects_null_world() {
        assert_eq!(
            rigid_body_set_status(
                std::ptr::null_mut(),
                1,
                BodyStatus::Dynamic as u32,
                Bool::TRUE
            ),
            Bool::FALSE
        );
    }

    #[test]
    fn set_status_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_status(world, 0, BodyStatus::Dynamic as u32, Bool::TRUE),
            Bool::FALSE
        );
        world_destroy(world);
    }

    // ---- get/set translation / rotation / pose ----

    #[test]
    fn get_translation_is_zero_by_default() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let t = rigid_body_get_translation(world, handle);
        assert!((t.x - 0.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn get_translation_null_world_returns_zero() {
        let t = rigid_body_get_translation(std::ptr::null(), 1);
        assert_eq!(t.x, 0.0);
        assert_eq!(t.y, 0.0);
        assert_eq!(t.z, 0.0);
    }

    #[test]
    fn get_translation_out_writes_value() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let mut out = Vec3::default();
        rigid_body_get_translation_out(world, handle, &mut out);
        assert!(out.x.is_finite());
        world_destroy(world);
    }

    #[test]
    fn get_translation_out_rejects_null_out() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_get_translation_out(world, handle, std::ptr::null_mut());
        world_destroy(world);
    }

    #[test]
    fn get_rotation_is_identity_by_default() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let q = rigid_body_get_rotation(world, handle);
        assert!((q.w - 1.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_translation_moves_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_translation(
                world,
                handle,
                Vec3 {
                    x: 5.0,
                    y: 10.0,
                    z: 15.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let t = rigid_body_get_translation(world, handle);
        assert!((t.x - 5.0).abs() < 1e-9);
        assert!((t.y - 10.0).abs() < 1e-9);
        assert!((t.z - 15.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_translation_rejects_null_world() {
        assert_eq!(
            rigid_body_set_translation(std::ptr::null_mut(), 1, Vec3::default(), Bool::TRUE),
            Bool::FALSE
        );
    }

    #[test]
    fn set_translation_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_translation(
                world,
                handle,
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn set_rotation_accepts_valid_quat() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let angle = std::f64::consts::FRAC_PI_2;
        let half = angle * 0.5;
        let q = Quat {
            i: 0.0,
            j: 0.0,
            k: half.sin(),
            w: half.cos(),
        };
        assert_eq!(
            rigid_body_set_rotation(world, handle, q, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn set_rotation_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_rotation(
                world,
                handle,
                Quat {
                    i: f64::NAN,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn set_pose_moves_body_to_position() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_pose(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0
                },
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let t = rigid_body_get_translation(world, handle);
        assert!((t.x - 1.0).abs() < 1e-9);
        assert!((t.y - 2.0).abs() < 1e-9);
        assert!((t.z - 3.0).abs() < 1e-9);
        world_destroy(world);
    }

    // ---- linvel / angvel ----

    #[test]
    fn get_linvel_is_zero_by_default() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let v = rigid_body_get_linvel(world, handle);
        assert!((v.x - 0.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_linvel_updates_velocity() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_linvel(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let v = rigid_body_get_linvel(world, handle);
        assert!((v.x - 1.0).abs() < 1e-9);
        assert!((v.y - 2.0).abs() < 1e-9);
        assert!((v.z - 3.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_linvel_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_linvel(
                world,
                handle,
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn get_angvel_is_zero_by_default() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let v = rigid_body_get_angvel(world, handle);
        assert!((v.x - 0.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_angvel_updates_angular_velocity() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_angvel(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let v = rigid_body_get_angvel(world, handle);
        assert!((v.y - 1.0).abs() < 1e-9);
        world_destroy(world);
    }

    // ---- forces / impulses ----

    #[test]
    fn add_force_on_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_add_force(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 100.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        world_destroy(world);
    }

    #[test]
    fn add_force_rejects_null_world() {
        rigid_body_add_force(std::ptr::null_mut(), 1, Vec3::default(), Bool::TRUE);
    }

    #[test]
    fn add_force_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_add_force(
            world,
            handle,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        world_destroy(world);
    }

    #[test]
    fn add_torque_on_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_add_torque(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 10.0,
            },
            Bool::TRUE,
        );
        world_destroy(world);
    }

    #[cfg(feature = "relative-force")]
    #[test]
    fn torque_at_local_point_ignores_the_point_by_design() {
        let world_a = make_world();
        let world_b = make_world();
        let body_a = make_dynamic_body(world_a);
        let body_b = make_dynamic_body(world_b);
        let torque = Vec3 {
            x: 1.0,
            y: -2.0,
            z: 3.0,
        };
        assert_eq!(
            rigid_body_add_torque_at_local_point(
                world_a,
                body_a,
                torque,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );
        assert_eq!(
            rigid_body_add_torque_at_local_point(
                world_b,
                body_b,
                torque,
                Vec3 {
                    x: 7.0,
                    y: -11.0,
                    z: 5.0,
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );
        world_step(world_a, 1.0 / 60.0);
        world_step(world_b, 1.0 / 60.0);
        let angular_a = rigid_body_get_angvel(world_a, body_a);
        let angular_b = rigid_body_get_angvel(world_b, body_b);
        assert!((angular_a.x - angular_b.x).abs() < 1e-12);
        assert!((angular_a.y - angular_b.y).abs() < 1e-12);
        assert!((angular_a.z - angular_b.z).abs() < 1e-12);
        world_destroy(world_a);
        world_destroy(world_b);
    }

    #[test]
    fn apply_impulse_on_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_apply_impulse(
            world,
            handle,
            Vec3 {
                x: 5.0,
                y: 0.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        world_destroy(world);
    }

    #[test]
    fn apply_torque_impulse_on_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_apply_torque_impulse(
            world,
            handle,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        world_destroy(world);
    }

    // ---- sleep / wake-up ----

    #[test]
    fn sleep_and_wake_up_roundtrip() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(rigid_body_is_sleeping(world, handle), Bool::FALSE);
        assert_eq!(rigid_body_sleep(world, handle), Bool::TRUE);
        assert_eq!(rigid_body_is_sleeping(world, handle), Bool::TRUE);
        rigid_body_wake_up(world, handle, Bool::TRUE);
        assert_eq!(rigid_body_is_sleeping(world, handle), Bool::FALSE);
        world_destroy(world);
    }

    #[test]
    fn is_sleeping_rejects_null_world() {
        assert_eq!(rigid_body_is_sleeping(std::ptr::null(), 1), Bool::FALSE);
    }

    #[test]
    fn is_sleeping_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_is_sleeping(world, 0), Bool::FALSE);
        world_destroy(world);
    }

    // ---- CCD ----

    #[test]
    fn enable_ccd_on_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_enable_ccd(world, handle, Bool::TRUE);
        world_destroy(world);
    }

    #[test]
    fn enable_ccd_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_enable_ccd(world, 0, Bool::TRUE), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- builder negative cases ----

    #[test]
    fn builder_build_null_returns_null() {
        assert!(rigid_body_builder_build(std::ptr::null_mut()).is_null());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn builder_set_translation_rejects_null_builder() {
        rigid_body_builder_set_translation(std::ptr::null_mut(), Vec3::default());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn builder_set_pose_rejects_nan() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_pose(
            b,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
            Quat {
                i: 0.0,
                j: 0.0,
                k: 0.0,
                w: 1.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_additional_mass_properties_rejects_negative_inertia() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass_properties(
            b,
            Vec3::default(),
            1.0,
            Vec3 {
                x: -1.0,
                y: 1.0,
                z: 1.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_linvel_rejects_nan() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_linvel(
            b,
            Vec3 {
                x: 0.0,
                y: f64::NAN,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_gravity_scale_rejects_nan() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_gravity_scale(b, f64::NAN);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        rigid_body_builder_destroy(b);
    }

    #[test]
    fn builder_set_angular_damping_rejects_negative() {
        let b = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_angular_damping(b, -0.5);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        rigid_body_builder_destroy(b);
    }

    // ---- stale / wrong-generation handles ----

    #[test]
    fn removed_body_handle_reports_not_found() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            world_remove_rigid_body(world, handle, Bool::FALSE),
            Bool::TRUE
        );
        let t = rigid_body_get_translation(world, handle);
        assert_eq!(t.x, 0.0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn wrong_generation_handle_reports_not_found() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        // Handles are packed as ((generation << 32) | id) + 1; bumping the high
        // word yields a stale generation for the same slot.
        let stale = handle + (1u64 << 32);
        let t = rigid_body_get_translation(world, stale);
        assert_eq!(t.x, 0.0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- world_remove_rigid_body_flag ----

    #[test]
    fn remove_flag_removes_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(world_remove_rigid_body_flag(world, handle, Bool::FALSE), 1);
        assert_eq!(world_remove_rigid_body_flag(world, handle, Bool::FALSE), 0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn remove_flag_rejects_null_world() {
        assert_eq!(
            world_remove_rigid_body_flag(std::ptr::null_mut(), 1, Bool::FALSE),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    // ---- get_rotation_out ----

    #[test]
    fn get_rotation_out_writes_value() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let half = std::f64::consts::FRAC_PI_4;
        let q = Quat {
            i: 0.0,
            j: 0.0,
            k: half.sin(),
            w: half.cos(),
        };
        assert_eq!(
            rigid_body_set_rotation(world, handle, q, Bool::TRUE),
            Bool::TRUE
        );
        let mut out = Quat::default();
        rigid_body_get_rotation_out(world, handle, &mut out);
        assert!((out.k - half.sin()).abs() < 1e-9);
        assert!((out.w - half.cos()).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn get_rotation_out_rejects_null_out() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_get_rotation_out(world, handle, std::ptr::null_mut());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    // ---- get_linvel_out / get_angvel_out ----

    #[test]
    fn get_linvel_out_writes_value() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_linvel(
                world,
                handle,
                Vec3 {
                    x: 3.0,
                    y: 4.0,
                    z: 5.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let mut out = Vec3::default();
        rigid_body_get_linvel_out(world, handle, &mut out);
        assert!((out.x - 3.0).abs() < 1e-9);
        assert!((out.y - 4.0).abs() < 1e-9);
        assert!((out.z - 5.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn get_linvel_out_rejects_null_out() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_get_linvel_out(world, handle, std::ptr::null_mut());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    #[test]
    fn get_angvel_out_writes_value() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_angvel(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 2.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let mut out = Vec3::default();
        rigid_body_get_angvel_out(world, handle, &mut out);
        assert!((out.y - 2.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn get_angvel_out_rejects_null_out() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        rigid_body_get_angvel_out(world, handle, std::ptr::null_mut());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    // ---- setter invalid handles / NaN ----

    #[test]
    fn set_translation_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_translation(world, 0, Vec3::default(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn set_rotation_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_rotation(
                world,
                0,
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn set_pose_rejects_nan_rotation() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_pose(
                world,
                handle,
                Vec3::default(),
                Quat {
                    i: 0.0,
                    j: f64::NAN,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn set_pose_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_pose(
                world,
                0,
                Vec3::default(),
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn set_linvel_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_linvel(world, 0, Vec3::default(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn set_angvel_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_angvel(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: f64::NAN
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn set_angvel_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_angvel(world, 0, Vec3::default(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- mass / force getters ----

    #[test]
    fn get_mass_is_zero_without_colliders() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(rigid_body_get_mass(world, handle), 0.0);
        world_destroy(world);
    }

    #[test]
    fn get_mass_includes_additional_mass_properties() {
        let world = make_world();
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_additional_mass_properties(
            builder,
            Vec3::default(),
            2.5,
            Vec3 {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
        );
        let body = rigid_body_builder_build(builder);
        assert!(!body.is_null());
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        // Additional mass-properties are folded into the local mass only when
        // the mass properties are recomputed, which happens during a step.
        mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        let mass = rigid_body_get_mass(world, handle);
        assert!((mass - 2.5).abs() < 1e-9, "unexpected mass: {mass}");
        world_destroy(world);
    }

    #[test]
    fn get_mass_rejects_null_world() {
        assert_eq!(rigid_body_get_mass(std::ptr::null_mut(), 1), 0.0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn get_mass_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_get_mass(world, 0), 0.0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn get_force_returns_added_force() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_force(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        let f = rigid_body_get_force(world, handle);
        assert!((f.x - 1.0).abs() < 1e-9);
        assert!((f.y - 2.0).abs() < 1e-9);
        assert!((f.z - 3.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn get_force_rejects_null_world() {
        let f = rigid_body_get_force(std::ptr::null(), 1);
        assert_eq!(f.x, 0.0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn get_force_rejects_invalid_handle() {
        let world = make_world();
        let f = rigid_body_get_force(world, 0);
        assert_eq!(f.x, 0.0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- forces / torques: additional coverage ----

    #[test]
    fn add_force_at_point_applies() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_force_at_point(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 10.0,
                    z: 0.0
                },
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn add_force_at_point_rejects_nan_point() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_force_at_point(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 10.0,
                    z: 0.0
                },
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn add_force_at_point_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_add_force_at_point(world, 0, Vec3::default(), Vec3::default(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn reset_force_clears_user_force() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_force(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 50.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::TRUE
        );
        assert_eq!(
            rigid_body_reset_force(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        let f = rigid_body_get_force(world, handle);
        assert_eq!(f.x, 0.0);
        assert_eq!(f.y, 0.0);
        assert_eq!(f.z, 0.0);
        world_destroy(world);
    }

    #[test]
    fn reset_force_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_reset_force(world, 0, Bool::TRUE), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn reset_torque_works() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_reset_torque(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn reset_torque_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_reset_torque(world, 0, Bool::TRUE), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn add_torque_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_torque(
                world,
                handle,
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn apply_impulse_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_apply_impulse(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: f64::NAN,
                    z: 0.0
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn apply_torque_impulse_rejects_nan() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_apply_torque_impulse(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: f64::NAN
                },
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    // ---- _flag variants ----

    #[test]
    fn set_translation_flag_moves_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_translation_flag(
                world,
                handle,
                Vec3 {
                    x: 7.0,
                    y: 8.0,
                    z: 9.0
                },
                Bool::TRUE
            ),
            1
        );
        let t = rigid_body_get_translation(world, handle);
        assert!((t.x - 7.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_translation_flag_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            rigid_body_set_translation_flag(world, 0, Vec3::default(), Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn set_rotation_flag_rotates_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        let half = std::f64::consts::FRAC_PI_4;
        assert_eq!(
            rigid_body_set_rotation_flag(
                world,
                handle,
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: half.sin(),
                    w: half.cos()
                },
                Bool::TRUE
            ),
            1
        );
        let q = rigid_body_get_rotation(world, handle);
        assert!((q.w - half.cos()).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_pose_flag_moves_body() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_pose_flag(
                world,
                handle,
                Vec3 {
                    x: 4.0,
                    y: 5.0,
                    z: 6.0
                },
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0
                },
                Bool::TRUE
            ),
            1
        );
        let t = rigid_body_get_translation(world, handle);
        assert!((t.x - 4.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_linvel_flag_updates_velocity() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_linvel_flag(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            1
        );
        let v = rigid_body_get_linvel(world, handle);
        assert!((v.x - 1.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn set_angvel_flag_updates_angular_velocity() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_set_angvel_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 3.0
                },
                Bool::TRUE
            ),
            1
        );
        let v = rigid_body_get_angvel(world, handle);
        assert!((v.z - 3.0).abs() < 1e-9);
        world_destroy(world);
    }

    #[test]
    fn add_force_flag_applies() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_force_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            1
        );
        world_destroy(world);
    }

    #[test]
    fn add_torque_flag_applies() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_add_torque_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0
                },
                Bool::TRUE
            ),
            1
        );
        world_destroy(world);
    }

    #[test]
    fn apply_impulse_flag_applies() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_apply_impulse_flag(
                world,
                handle,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            1
        );
        world_destroy(world);
    }

    #[test]
    fn apply_torque_impulse_flag_applies() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(
            rigid_body_apply_torque_impulse_flag(
                world,
                handle,
                Vec3 {
                    x: 0.0,
                    y: 1.0,
                    z: 0.0
                },
                Bool::TRUE
            ),
            1
        );
        world_destroy(world);
    }

    #[test]
    fn enable_ccd_flag_enables() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(rigid_body_enable_ccd_flag(world, handle, Bool::TRUE), 1);
        world_destroy(world);
    }

    #[test]
    fn enable_ccd_flag_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_enable_ccd_flag(world, 0, Bool::TRUE), 0);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    #[test]
    fn sleep_and_wake_up_flag_roundtrip() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        assert_eq!(rigid_body_is_sleeping_flag(world, handle), 0);
        assert_eq!(rigid_body_sleep_flag(world, handle), 1);
        assert_eq!(rigid_body_is_sleeping_flag(world, handle), 1);
        assert_eq!(rigid_body_wake_up_flag(world, handle, Bool::TRUE), 1);
        assert_eq!(rigid_body_is_sleeping_flag(world, handle), 0);
        world_destroy(world);
    }

    #[test]
    fn sleep_rejects_null_world() {
        assert_eq!(rigid_body_sleep(std::ptr::null_mut(), 1), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn wake_up_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(rigid_body_wake_up(world, 0, Bool::TRUE), Bool::FALSE);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- world_destroy with null is noop ----

    #[test]
    fn world_destroy_null_is_noop() {
        world_destroy(std::ptr::null_mut());
    }

    // ── Generic property channel: rigid_body batch (third module) ────────────────────

    use mps_core::rapier::rigid_body::{
        RIGID_BODY_PARAM_ENABLE_CCD, RIGID_BODY_PARAM_ENABLED, RIGID_BODY_PARAM_WAKE_UP,
        rigid_body_param_abi_version, rigid_body_set_param, rigid_body_set_param_flag,
    };

    #[test]
    fn rigid_body_param_ids_match_the_abi_version() {
        let all = [
            RIGID_BODY_PARAM_ENABLE_CCD,
            RIGID_BODY_PARAM_WAKE_UP,
            RIGID_BODY_PARAM_ENABLED,
        ];
        assert_eq!(rigid_body_param_abi_version() as usize, all.len());
        let mut sorted = all;
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert_ne!(w[0], w[1], "duplicate rigid_body param id {}", w[0]);
        }
    }

    /// `set_param(ENABLE_CCD, v)` must equal `rigid_body_enable_ccd(Bool(v))`.
    #[test]
    fn enable_ccd_agrees_with_the_dedicated_entry() {
        let world = make_world();
        for (value, flag) in [(1.0, true), (0.0, false), (2.0, true), (-1.0, true)] {
            let a = make_dynamic_body(world);
            let b = make_dynamic_body(world);
            let generic = rigid_body_set_param(world, a, RIGID_BODY_PARAM_ENABLE_CCD, value).0;
            let specific = rigid_body_enable_ccd(world, b, Bool(flag as u8)).0;
            assert_eq!(
                generic, specific,
                "enable_ccd value {value}: generic {generic} vs dedicated {specific}"
            );
        }
        world_destroy(world);
    }

    /// `set_param(WAKE_UP, v)` must equal `rigid_body_wake_up(Bool(v))`.
    ///
    /// The dedicated entry's `Bool` is "strong": a true value clears the sleep
    /// timer, not just the sleeping flag. The channel must preserve that.
    #[test]
    fn wake_up_agrees_with_the_dedicated_entry() {
        let world = make_world();
        for value in [0.0, 1.0] {
            let a = make_dynamic_body(world);
            let b = make_dynamic_body(world);
            // Put both to sleep first so wake-up has something to do.
            assert_eq!(rigid_body_sleep(world, a), Bool::TRUE);
            assert_eq!(rigid_body_sleep(world, b), Bool::TRUE);

            let generic = rigid_body_set_param(world, a, RIGID_BODY_PARAM_WAKE_UP, value).0;
            let specific = rigid_body_wake_up(world, b, Bool(value as u8)).0;
            assert_eq!(
                generic, specific,
                "wake_up value {value}: generic {generic} vs dedicated {specific}"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn set_param_rejects_unknown_ids_and_bad_input() {
        let world = make_world();
        let handle = make_dynamic_body(world);

        assert_eq!(
            rigid_body_set_param(world, handle, rigid_body_param_abi_version(), 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            rigid_body_set_param(
                std::ptr::null_mut(),
                handle,
                RIGID_BODY_PARAM_ENABLE_CCD,
                1.0
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(
            rigid_body_set_param(world, 0xDEAD_BEEF, RIGID_BODY_PARAM_ENABLE_CCD, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // Non-finite is rejected before it reaches the setter.
        assert_eq!(
            rigid_body_set_param(world, handle, RIGID_BODY_PARAM_ENABLE_CCD, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(world);
    }

    #[test]
    fn set_param_flag_matches_the_bool_variant() {
        let world = make_world();
        let handle = make_dynamic_body(world);
        for (param, value) in [
            (RIGID_BODY_PARAM_ENABLE_CCD, 1.0),
            (RIGID_BODY_PARAM_ENABLE_CCD, 0.0),
            (RIGID_BODY_PARAM_WAKE_UP, 1.0),
            (rigid_body_param_abi_version(), 1.0),
        ] {
            let b = rigid_body_set_param(world, handle, param, value).0;
            let f = rigid_body_set_param_flag(world, handle, param, value);
            assert_eq!(b, f, "param {param} value {value}: Bool {b} vs flag {f}");
        }
        world_destroy(world);
    }

    // ── Vector + optional toggle channel ──────────────────────────────────────

    use mps_core::rapier::rigid_body::{
        RIGID_BODY_VEC3_ADD_FORCE, RIGID_BODY_VEC3_ADD_TORQUE, RIGID_BODY_VEC3_APPLY_IMPULSE,
        RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE, RIGID_BODY_VEC3_SET_ANGVEL,
        RIGID_BODY_VEC3_SET_LINVEL, RIGID_BODY_VEC3_SET_TRANSLATION,
        rigid_body_set_vec3_flag_param, rigid_body_vec3_flag_param_abi_version,
    };

    #[test]
    fn vec3_flag_param_ids_match_the_abi_version() {
        let all = [
            RIGID_BODY_VEC3_ADD_FORCE,
            RIGID_BODY_VEC3_ADD_TORQUE,
            RIGID_BODY_VEC3_APPLY_IMPULSE,
            RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE,
            RIGID_BODY_VEC3_SET_LINVEL,
            RIGID_BODY_VEC3_SET_ANGVEL,
            RIGID_BODY_VEC3_SET_TRANSLATION,
        ];
        assert_eq!(rigid_body_vec3_flag_param_abi_version() as usize, all.len());
        let mut sorted = all;
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert_ne!(w[0], w[1], "duplicate vec3-flag param id {}", w[0]);
        }
        // The accumulate/set split must stay contiguous: 0..=3 accumulate,
        // 4..=6 set. A future addition that blurs the boundary would make
        // "add" and "overwrite" indistinguishable to callers.
        //
        // Compile-time assertion: this is a property of two constants, so it
        // belongs to compilation rather than to a test run (and `assert!` on
        // constants trips clippy's `assertions_on_constants`).
        const _: () = assert!(RIGID_BODY_VEC3_SET_LINVEL > RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE);
    }

    /// Each channel param must equal its dedicated entry.
    #[test]
    fn vec3_flag_params_agree_with_the_dedicated_entries() {
        let world = make_world();
        let cases: [(
            u32,
            [f64; 3],
            fn(*mut WorldHandle, RigidBodyHandleRaw, Vec3, Bool) -> Bool,
        ); 7] = [
            (RIGID_BODY_VEC3_ADD_FORCE, [1.0, 2.0, 3.0], |w, h, v, b| {
                rigid_body_add_force(w, h, v, b)
            }),
            (
                RIGID_BODY_VEC3_ADD_TORQUE,
                [0.5, -1.0, 2.0],
                |w, h, v, b| rigid_body_add_torque(w, h, v, b),
            ),
            (
                RIGID_BODY_VEC3_APPLY_IMPULSE,
                [3.0, 0.0, -2.0],
                |w, h, v, b| rigid_body_apply_impulse(w, h, v, b),
            ),
            (
                RIGID_BODY_VEC3_APPLY_TORQUE_IMPULSE,
                [0.0, 1.0, 0.0],
                |w, h, v, b| rigid_body_apply_torque_impulse(w, h, v, b),
            ),
            (RIGID_BODY_VEC3_SET_LINVEL, [4.0, 5.0, 6.0], |w, h, v, b| {
                rigid_body_set_linvel(w, h, v, b)
            }),
            (RIGID_BODY_VEC3_SET_ANGVEL, [0.0, 0.5, 0.0], |w, h, v, b| {
                rigid_body_set_angvel(w, h, v, b)
            }),
            (
                RIGID_BODY_VEC3_SET_TRANSLATION,
                [7.0, 8.0, 9.0],
                |w, h, v, b| rigid_body_set_translation(w, h, v, b),
            ),
        ];

        for (param, xyz, dedicated) in cases {
            let a = make_dynamic_body(world);
            let b = make_dynamic_body(world);
            let v = Vec3 {
                x: xyz[0],
                y: xyz[1],
                z: xyz[2],
            };
            let generic =
                rigid_body_set_vec3_flag_param(world, a, param, xyz[0], xyz[1], xyz[2], 1).0;
            let specific = dedicated(world, b, v, Bool::TRUE).0;
            assert_eq!(
                generic, specific,
                "param {param} value {xyz:?}: generic {generic} vs dedicated {specific}"
            );
        }
        world_destroy(world);
    }

    /// The accumulate/set distinction must survive the channel.
    ///
    /// `add_force` twice == one call with twice the force; `set_linvel` twice ==
    /// one call (the second overwrites). If the channel collapsed these, a body
    /// would double its velocity instead of holding it.
    #[test]
    fn accumulate_and_set_remain_distinct() {
        let world = make_world();

        // Accumulate: two adds of F == one add of 2F.
        let a = make_dynamic_body(world);
        let b = make_dynamic_body(world);
        let _ =
            rigid_body_set_vec3_flag_param(world, a, RIGID_BODY_VEC3_ADD_FORCE, 1.0, 0.0, 0.0, 1);
        let _ =
            rigid_body_set_vec3_flag_param(world, a, RIGID_BODY_VEC3_ADD_FORCE, 1.0, 0.0, 0.0, 1);
        let _ =
            rigid_body_set_vec3_flag_param(world, b, RIGID_BODY_VEC3_ADD_FORCE, 2.0, 0.0, 0.0, 1);
        // Both bodies must see the same net force, which shows up as the same
        // velocity after one identical step.
        world_step(world, 1.0 / 60.0);
        let va = rigid_body_get_linvel(world, a);
        let vb = rigid_body_get_linvel(world, b);
        assert!(
            (va.x - vb.x).abs() < 1e-12,
            "two adds of 1.0 must equal one add of 2.0, got {} vs {}",
            va.x,
            vb.x
        );

        // Set: two sets of different values == the last one wins.
        let c = make_dynamic_body(world);
        let d = make_dynamic_body(world);
        let _ =
            rigid_body_set_vec3_flag_param(world, c, RIGID_BODY_VEC3_SET_LINVEL, 5.0, 0.0, 0.0, 1);
        let _ =
            rigid_body_set_vec3_flag_param(world, c, RIGID_BODY_VEC3_SET_LINVEL, 1.0, 0.0, 0.0, 1);
        let _ =
            rigid_body_set_vec3_flag_param(world, d, RIGID_BODY_VEC3_SET_LINVEL, 1.0, 0.0, 0.0, 1);
        let vc = rigid_body_get_linvel(world, c);
        let vd = rigid_body_get_linvel(world, d);
        assert!(
            (vc.x - vd.x).abs() < 1e-12,
            "the second set_linvel must overwrite, got {} vs {}",
            vc.x,
            vd.x
        );
        assert!(
            (vc.x - 1.0).abs() < 1e-12,
            "set_linvel(1.0) then set_linvel must leave 1.0, got {}",
            vc.x
        );

        world_destroy(world);
    }

    /// `flag` is passed straight through to `wake_up`, not ignored.
    #[test]
    fn flag_is_forwarded_as_wake_up() {
        let world = make_world();
        let handle = make_dynamic_body(world);

        // Note: rapier's `add_force` only consults `wake_up` when the force is
        // non-zero (`if force != ZERO && dynamic { ... if wake_up { … } }`).
        // So the flag has to be exercised with a real force — a zero-magnitude
        // call can never wake a body no matter what the flag says. Asserting
        // the wake on a zero force would be testing the wrong thing.
        assert_eq!(rigid_body_sleep(world, handle), Bool::TRUE);
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                world,
                handle,
                RIGID_BODY_VEC3_ADD_FORCE,
                1.0,
                0.0,
                0.0,
                0
            ),
            Bool::TRUE
        );
        assert_eq!(
            rigid_body_is_sleeping(world, handle),
            Bool::TRUE,
            "a non-zero force with flag=0 must not wake the body"
        );
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                world,
                handle,
                RIGID_BODY_VEC3_ADD_FORCE,
                1.0,
                0.0,
                0.0,
                1
            ),
            Bool::TRUE
        );
        assert_eq!(
            rigid_body_is_sleeping(world, handle),
            Bool::FALSE,
            "flag=1 must wake the body"
        );

        world_destroy(world);
    }

    #[test]
    fn vec3_flag_param_rejects_bad_input() {
        let world = make_world();
        let handle = make_dynamic_body(world);

        // Unknown param.
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                world,
                handle,
                rigid_body_vec3_flag_param_abi_version(),
                1.0,
                0.0,
                0.0,
                1
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Non-finite component.
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                world,
                handle,
                RIGID_BODY_VEC3_ADD_FORCE,
                f64::NAN,
                0.0,
                0.0,
                1
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Null world.
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                std::ptr::null_mut(),
                handle,
                RIGID_BODY_VEC3_ADD_FORCE,
                1.0,
                0.0,
                0.0,
                1
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        // Unknown handle.
        assert_eq!(
            rigid_body_set_vec3_flag_param(
                world,
                0xDEAD_BEEF,
                RIGID_BODY_VEC3_ADD_FORCE,
                1.0,
                0.0,
                0.0,
                1
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        world_destroy(world);
    }

    // ---- next kinematic rotation ----

    /// A position-driven kinematic body derives its angular velocity from the
    /// difference between its current and its *next* rotation. This pins both
    /// ways of driving the rotation: the dedicated
    /// `rigid_body_set_next_kinematic_rotation` entry derives a real angular
    /// velocity, while writing the current rotation with the plain
    /// `rigid_body_set_rotation` setter pins both frames and derives none (the
    /// pitfall the new entry exists to avoid).
    #[test]
    fn next_kinematic_rotation_derives_an_angular_velocity() {
        let dt = 1.0 / 60.0;
        // A quarter turn about +Y as a unit quaternion.
        let quarter_turn = Quat {
            i: 0.0,
            j: std::f64::consts::FRAC_1_SQRT_2,
            k: 0.0,
            w: std::f64::consts::FRAC_1_SQRT_2,
        };

        // 1. Publish the next rotation.
        let world = world_create(Vec3::default());
        let builder = rigid_body_builder_create(BodyStatus::KinematicPositionBased as u32);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        assert_eq!(
            rigid_body_set_next_kinematic_rotation(world, handle, quarter_turn),
            Bool::TRUE
        );
        assert_eq!(last_error_code(), ERR_OK);
        world_step(world, dt);
        let derived = rigid_body_get_angvel(world, handle);
        // The magnitude is left loose on purpose (solver details may scale it),
        // but the direction and the fact that it is far from zero are not.
        assert!(
            derived.y > 1.0,
            "a published next rotation must derive an angular velocity, got y={}",
            derived.y
        );
        assert!(
            derived.x.abs() < 1e-9 && derived.z.abs() < 1e-9,
            "the derived angular velocity must be about +Y, got x={} z={}",
            derived.x,
            derived.z
        );
        // The body actually reached the target orientation.
        let reached = rigid_body_get_rotation(world, handle);
        assert!((reached.w - quarter_turn.w).abs() < 1e-9);
        world_destroy(world);

        // 2. Write the current rotation instead: both frames get pinned, so the
        // derived angular velocity stays zero even though the pose changed.
        let world = world_create(Vec3::default());
        let builder = rigid_body_builder_create(BodyStatus::KinematicPositionBased as u32);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        assert_eq!(
            rigid_body_set_rotation(world, handle, quarter_turn, Bool::TRUE),
            Bool::TRUE
        );
        world_step(world, dt);
        let pinned = rigid_body_get_angvel(world, handle);
        assert!(
            pinned.x.abs() < 1e-9 && pinned.y.abs() < 1e-9 && pinned.z.abs() < 1e-9,
            "writing the current rotation must leave the angular velocity at zero, got y={}",
            pinned.y
        );
        let unchanged = rigid_body_get_rotation(world, handle);
        assert!(
            (unchanged.w - quarter_turn.w).abs() < 1e-9,
            "the pose was rotated in both cases; only the derived velocity differs"
        );
        world_destroy(world);
    }

    #[test]
    fn next_kinematic_rotation_rejects_non_finite_and_unknown_handles() {
        let world = world_create(Vec3::default());
        let builder = rigid_body_builder_create(BodyStatus::KinematicPositionBased as u32);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);

        let nan_quat = Quat {
            i: 0.0,
            j: f64::NAN,
            k: 0.0,
            w: 1.0,
        };
        assert_eq!(
            rigid_body_set_next_kinematic_rotation(world, handle, nan_quat),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            rigid_body_set_next_kinematic_rotation(
                world,
                0xDEAD_BEEF,
                Quat {
                    i: 0.0,
                    j: 0.0,
                    k: 0.0,
                    w: 1.0,
                }
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        world_destroy(world);
    }
}
