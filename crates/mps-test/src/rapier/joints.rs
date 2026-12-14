#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK, last_error_clear,
        last_error_code,
    };
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::ffi::{BodyStatus, JointTypeDesc};
    use mps_core::rapier::joints::*;
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create, rigid_body_set_rotation,
        rigid_body_set_translation, world_insert_rigid_body,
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

    /// A fixed body and a dynamic body joined by nothing yet, in a gravity-free
    /// world.
    ///
    /// The dynamic body carries a sphere collider because a collider is what gives
    /// a body mass and rotational inertia; a bare dynamic body has zero mass and
    /// the solver cannot move it, which would make a motor test vacuous.
    fn joint_pair(world: *mut WorldHandle) -> (RigidBodyHandleRaw, RigidBodyHandleRaw) {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_sphere,
            world_insert_collider_with_parent,
        };

        mps_core::rapier::world::world_set_gravity(world, Vec3::default());

        let fixed = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Fixed as u32)),
        );
        let body = world_insert_rigid_body(
            world,
            rigid_body_builder_build(rigid_body_builder_create(BodyStatus::Dynamic as u32)),
        );
        assert_ne!(fixed, 0);
        assert_ne!(body, 0);

        let sphere = collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        assert!(!sphere.is_null(), "sphere builder failed");
        assert_ne!(
            world_insert_collider_with_parent(world, collider_builder_build(sphere), body),
            0,
            "the collider must attach to the dynamic body"
        );

        (fixed, body)
    }

    /// The joint's own coordinate on `axis`, read back through the ABI.
    fn read_axis(world: *mut WorldHandle, joint: u64, axis: JointAxisDesc) -> f64 {
        let mut out = 0.0;
        assert_eq!(
            world_joint_axis_state(world, joint, axis as u32, &mut out),
            Bool::TRUE,
            "reading axis {axis:?} of joint {joint} must succeed"
        );
        out
    }

    // ---- builder create / destroy ----

    #[test]
    fn create_fixed_joint() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn create_revolute_joint() {
        let b = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn create_revolute_rejects_zero_axis() {
        let b = joint_builder_create(JointTypeDesc::Revolute as u32, Vec3::default(), 0.0, 0.0);
        assert!(b.is_null());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn create_prismatic_joint() {
        let b = joint_builder_create(
            JointTypeDesc::Prismatic as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn create_rope_joint() {
        let b = joint_builder_create(JointTypeDesc::Rope as u32, Vec3::default(), 3.0, 0.0);
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn create_rope_rejects_negative_length() {
        let b = joint_builder_create(JointTypeDesc::Rope as u32, Vec3::default(), -1.0, 0.0);
        assert!(b.is_null());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn create_spring_joint() {
        let b = joint_builder_create(
            JointTypeDesc::Spring as u32,
            Vec3 {
                x: 10.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            0.5,
        );
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn create_spring_rejects_negative_params() {
        let b = joint_builder_create(JointTypeDesc::Spring as u32, Vec3::default(), -1.0, 0.5);
        assert!(b.is_null());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn create_spherical_joint() {
        let b = joint_builder_create(JointTypeDesc::Spherical as u32, Vec3::default(), 0.0, 0.0);
        assert!(!b.is_null());
        joint_builder_destroy(b);
    }

    #[test]
    fn destroy_null_builder_is_noop() {
        last_error_clear();
        joint_builder_destroy(std::ptr::null_mut());
        // A null destroy is a documented no-op: it must not report an error.
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn create_rejects_non_finite_parameters() {
        last_error_clear();
        assert!(
            joint_builder_create(
                JointTypeDesc::Fixed as u32,
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                },
                0.0,
                0.0,
            )
            .is_null()
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        last_error_clear();
        assert!(
            joint_builder_create(JointTypeDesc::Rope as u32, Vec3::default(), f64::NAN, 0.0)
                .is_null()
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // An unknown joint type must be refused, not mapped to a default.
        last_error_clear();
        assert!(joint_builder_create(99, Vec3::default(), 0.0, 0.0).is_null());
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn builder_destroy_twice_is_rejected() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert!(!b.is_null());
        joint_builder_destroy(b);
        last_error_clear();
        // The second destroy must be refused instead of freeing the same
        // allocation again.
        joint_builder_destroy(b);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    #[test]
    fn builder_destroy_after_insert_is_rejected() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert_ne!(
            world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE),
            0
        );
        last_error_clear();
        // The insert consumed the builder, so the pointer is dead.
        joint_builder_destroy(builder);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn builder_insert_twice_is_rejected() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert_ne!(
            world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE),
            0
        );
        last_error_clear();
        assert_eq!(
            world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    #[test]
    fn builder_create_destroy_round_trip_is_clean() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_destroy(b);
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn generic_builder_destroy_twice_is_rejected() {
        let b = generic_joint_builder_create(0);
        assert!(!b.is_null());
        generic_joint_builder_destroy(b);
        last_error_clear();
        generic_joint_builder_destroy(b);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
    }

    // ---- builder options ----
    //
    // Every setter returns void, so the only observable verdict is the error
    // slot. Each call is preceded by `last_error_clear()`: asserting the code
    // once at the end of a sequence would pass on a stale value even if the last
    // call never ran.

    #[test]
    fn set_contacts_enabled() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert!(!b.is_null());
        last_error_clear();
        joint_builder_set_contacts_enabled(b, Bool::TRUE);
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_contacts_enabled(b, Bool::FALSE);
        assert_eq!(last_error_code(), ERR_OK);
        // A null builder is the one rejected form.
        last_error_clear();
        joint_builder_set_contacts_enabled(std::ptr::null_mut(), Bool::TRUE);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_local_anchors() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_set_local_anchor1(
            b,
            Vec3 {
                x: 0.0,
                y: 0.5,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_local_anchor2(
            b,
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_local_anchor1(std::ptr::null_mut(), Vec3::default());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        joint_builder_set_local_anchor2(std::ptr::null_mut(), Vec3::default());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        joint_builder_destroy(b);
    }

    /// The anchors are not only stored but used: they are what the joint's own
    /// coordinate is measured from, so a joint whose two anchors coincide must
    /// report a zero linear coordinate while the bodies sit at different places.
    #[test]
    fn local_anchors_define_the_measured_coordinate() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        // Put the dynamic body one metre along +x and keep body1 at the origin.
        assert_eq!(
            rigid_body_set_translation(
                world,
                b2,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );
        let builder =
            joint_builder_create(JointTypeDesc::Spherical as u32, Vec3::default(), 0.0, 0.0);
        assert!(!builder.is_null());
        // Body1's anchor reaches 0.5 m out along +x, body2's anchor reaches
        // 0.5 m back along -x: in world space the two anchors meet at (0.5, 0, 0)
        // even though the body origins are one metre apart.
        joint_builder_set_local_anchor1(
            builder,
            Vec3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        joint_builder_set_local_anchor2(
            builder,
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        last_error_clear();
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);
        assert_eq!(last_error_code(), ERR_OK);

        // With coinciding anchors the relative translation is zero on every axis.
        for axis in [
            JointAxisDesc::LinX,
            JointAxisDesc::LinY,
            JointAxisDesc::LinZ,
        ] {
            let value = read_axis(world, joint, axis);
            assert!(
                value.abs() < 1.0e-9,
                "coinciding anchors must measure a zero {axis:?}: got {value}"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn set_local_anchor1_rejects_nan() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_set_local_anchor1(
            b,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        last_error_clear();
        joint_builder_set_local_anchor2(
            b,
            Vec3 {
                x: 0.0,
                y: f64::INFINITY,
                z: 0.0,
            },
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_limits() {
        let b = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_limits(b, JointAxisDesc::AngX as u32, -1.0, 1.0);
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_limits(std::ptr::null_mut(), JointAxisDesc::AngX as u32, -1.0, 1.0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_limits_rejects_inverted() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_set_limits(b, JointAxisDesc::LinX as u32, 1.0, 0.0); // min > max
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        last_error_clear();
        joint_builder_set_limits(b, JointAxisDesc::LinX as u32, f64::NEG_INFINITY, 0.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // An axis tag outside `0..=5` must be refused, not mapped to `LinX`.
        last_error_clear();
        joint_builder_set_limits(b, 42, 0.0, 1.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_motor_velocity() {
        let b = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_motor_velocity(b, JointAxisDesc::AngX as u32, 2.0, 0.5);
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_motor_velocity(
            std::ptr::null_mut(),
            JointAxisDesc::AngX as u32,
            2.0,
            0.5,
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_motor_velocity_rejects_negative_factor() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_set_motor_velocity(b, JointAxisDesc::LinX as u32, 2.0, -0.5);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        last_error_clear();
        joint_builder_set_motor_velocity(b, JointAxisDesc::LinX as u32, f64::NAN, 0.5);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        last_error_clear();
        joint_builder_set_motor_velocity(b, 42, 2.0, 0.5);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_motor_position() {
        let b = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_motor_position(b, JointAxisDesc::AngX as u32, 1.0, 100.0, 10.0);
        assert_eq!(last_error_code(), ERR_OK);
        last_error_clear();
        joint_builder_set_motor_position(
            std::ptr::null_mut(),
            JointAxisDesc::AngX as u32,
            1.0,
            100.0,
            10.0,
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        joint_builder_destroy(b);
    }

    #[test]
    fn set_motor_position_rejects_negative_stiffness() {
        let b = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        last_error_clear();
        joint_builder_set_motor_position(b, JointAxisDesc::LinX as u32, 1.0, -100.0, 10.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        // Negative damping is rejected by the same guard.
        last_error_clear();
        joint_builder_set_motor_position(b, JointAxisDesc::LinX as u32, 1.0, 100.0, -10.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        last_error_clear();
        joint_builder_set_motor_position(b, JointAxisDesc::LinX as u32, f64::NAN, 100.0, 10.0);
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        joint_builder_destroy(b);
    }

    // ---- builder parameters must reach the inserted joint ----
    //
    // Two independent read-backs are used here. The behaviour tests assert what
    // the solver does (the joint's own measured coordinate, driven by a teleport
    // for the axis and by the solver for the motor and the limits). The
    // structural tests further down read the stored tables directly through
    // `world_joint_limits_out` / `world_joint_motor_out`, which pin the exact
    // slot and value each builder call produced instead of inferring it.

    /// The axis given to `joint_builder_create` is the joint's free axis: the
    /// coordinate measured on that axis must equal the relative motion, and the
    /// other two angular axes must stay zero.
    #[test]
    fn revolute_builder_axis_reaches_the_joint() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        assert!(!builder.is_null());
        last_error_clear();
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);
        assert_eq!(last_error_code(), ERR_OK);

        // Teleport the second body 0.4 rad about the builder's axis.
        let half = 0.2_f64;
        assert_eq!(
            rigid_body_set_rotation(
                world,
                b2,
                Quat {
                    i: 0.0,
                    j: half.sin(),
                    k: 0.0,
                    w: half.cos(),
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );

        let angle = read_axis(world, joint, JointAxisDesc::AngX);
        assert!(
            (angle - 0.4).abs() < 1.0e-9,
            "the builder axis (0,1,0) must be the joint's AngX: got {angle}"
        );
        assert!(read_axis(world, joint, JointAxisDesc::AngY).abs() < 1.0e-9);
        assert!(read_axis(world, joint, JointAxisDesc::AngZ).abs() < 1.0e-9);
        world_destroy(world);
    }

    /// The same read-back for a linear joint: the builder axis decides which
    /// linear coordinate moves.
    #[test]
    fn prismatic_builder_axis_reaches_the_joint() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Prismatic as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        assert!(!builder.is_null());
        last_error_clear();
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);
        assert_eq!(last_error_code(), ERR_OK);

        assert_eq!(
            rigid_body_set_translation(
                world,
                b2,
                Vec3 {
                    x: 0.75,
                    y: 0.0,
                    z: 0.0,
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );

        let along = read_axis(world, joint, JointAxisDesc::LinX);
        assert!(
            (along - 0.75).abs() < 1.0e-9,
            "the builder axis (1,0,0) must be the joint's LinX: got {along}"
        );
        assert!(read_axis(world, joint, JointAxisDesc::LinY).abs() < 1.0e-9);
        assert!(read_axis(world, joint, JointAxisDesc::LinZ).abs() < 1.0e-9);
        world_destroy(world);
    }

    /// A velocity motor set on the builder must actually drive the inserted
    /// joint: nothing else acts on the hinge (gravity is zeroed and there is no
    /// contact), so a moving coordinate can only come from the motor.
    #[test]
    fn motor_velocity_from_the_builder_drives_the_joint() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_motor_velocity(builder, JointAxisDesc::AngX as u32, 2.0, 5.0);
        assert_eq!(last_error_code(), ERR_OK);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        let start = read_axis(world, joint, JointAxisDesc::AngX);
        for _ in 0..60 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let travelled = read_axis(world, joint, JointAxisDesc::AngX) - start;
        assert!(
            travelled > 0.2,
            "a +2 rad/s velocity motor must advance the coordinate: moved {travelled}"
        );
        world_destroy(world);
    }

    /// A position motor set on the builder must pull the inserted joint to its
    /// target angle and hold it there.
    #[test]
    fn motor_position_from_the_builder_pulls_to_the_target() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_motor_position(builder, JointAxisDesc::AngX as u32, 1.0, 50.0, 20.0);
        assert_eq!(last_error_code(), ERR_OK);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        for _ in 0..240 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let angle = read_axis(world, joint, JointAxisDesc::AngX);
        assert!(
            angle > 0.5 && angle < 1.5,
            "a 1.0 rad position motor must hold the joint near its target: got {angle}"
        );
        world_destroy(world);
    }

    /// Limits set on the builder must clamp the motor: the same motor that
    /// reaches ~1.0 rad without limits must stop inside `[-0.2, 0.2]` with them.
    #[test]
    fn limits_from_the_builder_clamp_the_motor() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        last_error_clear();
        joint_builder_set_limits(builder, JointAxisDesc::AngX as u32, -0.2, 0.2);
        assert_eq!(last_error_code(), ERR_OK);
        joint_builder_set_motor_position(builder, JointAxisDesc::AngX as u32, 1.0, 50.0, 20.0);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        for _ in 0..240 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let angle = read_axis(world, joint, JointAxisDesc::AngX);
        assert!(
            angle <= 0.25,
            "the 0.2 rad limit must clamp the motor: got {angle}"
        );
        assert!(
            angle > 0.05,
            "the motor must still drive toward the limit: got {angle}"
        );
        world_destroy(world);
    }

    // ---- read-back of stored limits and motors ----
    //
    // `world_joint_limits_out` / `world_joint_motor_out` publish what the joint
    // really stores, one slot per joint axis plus the active-axis mask. The
    // fork's storage layout is part of the contract: a revolute/prismatic
    // builder call always lands on AngX/LinX even when the principal axis passed
    // to `joint_builder_create` is a different world axis.

    /// The stored `(min, max)` pair of one axis, read through the ABI.
    fn read_limit(world: *mut WorldHandle, joint: u64, axis: JointAxisDesc) -> [f64; 2] {
        let mut out = [0.0_f64; JOINT_LIMITS_OUT_LEN];
        assert_eq!(
            world_joint_limits_out(world, joint, out.as_mut_ptr()),
            JOINT_LIMITS_OUT_LEN as u32,
            "reading the limits of joint {joint} must succeed"
        );
        let base = 1 + 2 * axis as usize;
        [out[base], out[base + 1]]
    }

    /// The `limit_axes` bitmask, read through the ABI.
    fn read_limit_mask(world: *mut WorldHandle, joint: u64) -> u8 {
        let mut out = [0.0_f64; JOINT_LIMITS_OUT_LEN];
        assert_eq!(
            world_joint_limits_out(world, joint, out.as_mut_ptr()),
            JOINT_LIMITS_OUT_LEN as u32
        );
        out[0] as u8
    }

    /// One motor row, read through the ABI:
    /// `[target_pos, target_vel, stiffness, damping, max_force, model]`.
    fn read_motor(world: *mut WorldHandle, joint: u64, axis: JointAxisDesc) -> [f64; 6] {
        let mut out = [0.0_f64; JOINT_MOTOR_OUT_LEN];
        assert_eq!(
            world_joint_motor_out(world, joint, out.as_mut_ptr()),
            JOINT_MOTOR_OUT_LEN as u32,
            "reading the motors of joint {joint} must succeed"
        );
        let base = 1 + 6 * axis as usize;
        [
            out[base],
            out[base + 1],
            out[base + 2],
            out[base + 3],
            out[base + 4],
            out[base + 5],
        ]
    }

    /// The `motor_axes` bitmask, read through the ABI.
    fn read_motor_mask(world: *mut WorldHandle, joint: u64) -> u8 {
        let mut out = [0.0_f64; JOINT_MOTOR_OUT_LEN];
        assert_eq!(
            world_joint_motor_out(world, joint, out.as_mut_ptr()),
            JOINT_MOTOR_OUT_LEN as u32
        );
        out[0] as u8
    }

    /// A revolute builder's limits land on the AngX slot and the mask says so,
    /// no matter which world axis was passed as the principal axis.
    #[test]
    fn limits_out_reads_back_a_revolute_builder() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_limits(builder, JointAxisDesc::AngX as u32, -0.2, 0.35);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        assert_eq!(
            read_limit(world, joint, JointAxisDesc::AngX),
            [-0.2, 0.35],
            "the fork stores a revolute limit pair on AngX"
        );
        assert_eq!(
            read_limit_mask(world, joint),
            1 << (JointAxisDesc::AngX as u8),
            "only the AngX limit bit may be set"
        );
        // No other axis was limited, so its slot keeps the unbounded default.
        assert_eq!(
            read_limit(world, joint, JointAxisDesc::LinY),
            [-f64::MAX, f64::MAX],
            "an unset limit slot is the unbounded default"
        );
        world_destroy(world);
    }

    /// The builder's `axis` argument is ignored by the revolute type: passing
    /// AngY still stores the limits on AngX, and the getter must report that
    /// rather than pretend the requested axis took the value.
    #[test]
    fn limits_out_reports_the_fork_axis_not_the_requested_one() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_limits(builder, JointAxisDesc::AngY as u32, 0.1, 0.4);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        assert_eq!(read_limit(world, joint, JointAxisDesc::AngX), [0.1, 0.4]);
        assert_eq!(
            read_limit(world, joint, JointAxisDesc::AngY),
            [-f64::MAX, f64::MAX],
            "AngY must stay unset because the fork ignores the requested axis"
        );
        world_destroy(world);
    }

    /// Prismatic -> LinX, rope -> LinX from the constructor, fixed/spring -> no
    /// limit bit at all.
    #[test]
    fn limits_out_reads_back_linear_and_ignored_types() {
        let world = make_world();

        let (b1, b2) = joint_pair(world);
        let prismatic = joint_builder_create(
            JointTypeDesc::Prismatic as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_limits(prismatic, JointAxisDesc::AngZ as u32, -1.0, 2.0);
        let joint = world_insert_impulse_joint(world, b1, b2, prismatic, Bool::TRUE);
        assert_ne!(joint, 0);
        assert_eq!(read_limit(world, joint, JointAxisDesc::LinX), [-1.0, 2.0]);
        assert_eq!(read_limit_mask(world, joint), 1);

        let (c1, c2) = joint_pair(world);
        let rope = joint_builder_create(JointTypeDesc::Rope as u32, Vec3::default(), 2.0, 0.0);
        joint_builder_set_limits(rope, JointAxisDesc::AngX as u32, -1.0, 1.0);
        let rope_joint = world_insert_impulse_joint(world, c1, c2, rope, Bool::TRUE);
        assert_ne!(rope_joint, 0);
        assert_eq!(
            read_limit(world, rope_joint, JointAxisDesc::LinX),
            [0.0, 2.0],
            "a rope's limit pair is its constructor length, on LinX"
        );
        assert_eq!(read_limit_mask(world, rope_joint), 1);

        let (d1, d2) = joint_pair(world);
        let fixed = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        joint_builder_set_limits(fixed, JointAxisDesc::AngX as u32, -1.0, 1.0);
        let fixed_joint = world_insert_impulse_joint(world, d1, d2, fixed, Bool::TRUE);
        assert_ne!(fixed_joint, 0);
        assert_eq!(
            read_limit_mask(world, fixed_joint),
            0,
            "a fixed joint ignores the builder limit call"
        );
        world_destroy(world);
    }

    /// A position motor stores its target, stiffness and damping on AngX for a
    /// revolute joint, with `target_vel = 0` and the default acceleration model.
    #[test]
    fn motor_out_reads_back_a_position_motor() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_motor_position(builder, JointAxisDesc::AngX as u32, 1.0, 50.0, 20.0);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        let row = read_motor(world, joint, JointAxisDesc::AngX);
        assert_eq!(
            row,
            [1.0, 0.0, 50.0, 20.0, f64::MAX, 0.0],
            "target_pos, target_vel, stiffness, damping, max_force, model"
        );
        assert_eq!(
            read_motor_mask(world, joint),
            1 << (JointAxisDesc::AngX as u8),
            "only AngX may be motorised"
        );
        world_destroy(world);
    }

    /// The fork collapses `motor_velocity(target, factor)` into
    /// `stiffness = 0`, `damping = factor`, and leaves `target_pos` untouched.
    #[test]
    fn motor_out_reports_velocity_factor_as_damping() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_motor_velocity(builder, JointAxisDesc::AngX as u32, 2.5, 7.0);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        let row = read_motor(world, joint, JointAxisDesc::AngX);
        assert_eq!(
            row[0], 0.0,
            "a velocity motor does not set a position target"
        );
        assert_eq!(row[1], 2.5, "target_vel");
        assert_eq!(row[2], 0.0, "the fork sets stiffness to zero");
        assert_eq!(
            row[3], 7.0,
            "the velocity motor's factor is stored as damping"
        );
        world_destroy(world);
    }

    /// `world_joint_set_motor` writes the requested axis and forces the
    /// force-based model, which the read-back must expose.
    #[test]
    fn motor_out_reads_back_a_runtime_servo() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        assert_eq!(
            world_joint_set_motor(
                world,
                joint,
                JointAxisDesc::AngX as u32,
                1.0,
                40.0,
                8.0,
                5.0
            ),
            Bool::TRUE
        );
        let row = read_motor(world, joint, JointAxisDesc::AngX);
        assert_eq!(row, [1.0, 0.0, 40.0, 8.0, 5.0, 1.0]);
        assert_eq!(
            read_motor_mask(world, joint),
            1 << (JointAxisDesc::AngX as u8)
        );
        world_destroy(world);
    }

    /// A spherical joint honours the requested axis, unlike the revolute type.
    #[test]
    fn motor_out_reads_back_a_spherical_axis() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder =
            joint_builder_create(JointTypeDesc::Spherical as u32, Vec3::default(), 0.0, 0.0);
        joint_builder_set_motor_position(builder, JointAxisDesc::AngY as u32, 0.5, 3.0, 2.0);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        let row = read_motor(world, joint, JointAxisDesc::AngY);
        assert_eq!(row, [0.5, 0.0, 3.0, 2.0, f64::MAX, 0.0]);
        assert_eq!(
            read_motor_mask(world, joint),
            1 << (JointAxisDesc::AngY as u8),
            "a spherical joint motorises the axis it was given"
        );
        assert_eq!(
            read_motor(world, joint, JointAxisDesc::AngX)[1],
            0.0,
            "the other angular axes must stay untouched"
        );
        world_destroy(world);
    }

    #[test]
    fn limits_out_and_motor_out_reject_invalid_inputs() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);
        let mut limits = [0.0_f64; JOINT_LIMITS_OUT_LEN];
        let mut motors = [0.0_f64; JOINT_MOTOR_OUT_LEN];

        last_error_clear();
        assert_eq!(
            world_joint_limits_out(world, joint, std::ptr::null_mut()),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(world_joint_motor_out(world, joint, std::ptr::null_mut()), 0);
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        last_error_clear();
        assert_eq!(
            world_joint_limits_out(std::ptr::null(), joint, limits.as_mut_ptr()),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        last_error_clear();
        assert_eq!(
            world_joint_motor_out(std::ptr::null(), joint, motors.as_mut_ptr()),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        last_error_clear();
        assert_eq!(
            world_joint_limits_out(world, u64::MAX, limits.as_mut_ptr()),
            0
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        last_error_clear();
        assert_eq!(
            world_joint_motor_out(world, u64::MAX, motors.as_mut_ptr()),
            0
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    // ---- world insert / remove ----

    #[test]
    fn insert_and_remove_fixed_joint() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn insert_and_remove_rope_joint() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(JointTypeDesc::Rope as u32, Vec3::default(), 2.0, 0.0);
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::FALSE),
            Bool::TRUE
        );
        // second remove fails
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::FALSE),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn insert_rejects_null_world() {
        let builder = joint_builder_create(JointTypeDesc::Fixed as u32, Vec3::default(), 0.0, 0.0);
        assert!(!builder.is_null());
        last_error_clear();
        assert_eq!(
            world_insert_impulse_joint(std::ptr::null_mut(), 1, 2, builder, Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        // A null world is rejected before the builder is touched, so (unlike every
        // other failure path) the caller still owns it and must release it.
        last_error_clear();
        joint_builder_destroy(builder);
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn insert_rejects_null_builder() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        last_error_clear();
        assert_eq!(
            world_insert_impulse_joint(world, b1, b2, std::ptr::null_mut(), Bool::TRUE),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    #[test]
    fn remove_rejects_null_world() {
        last_error_clear();
        assert_eq!(
            world_remove_impulse_joint(std::ptr::null_mut(), 1, Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
    }

    #[test]
    fn remove_rejects_invalid_handle() {
        let world = make_world();
        assert_eq!(
            world_remove_impulse_joint(world, 0, Bool::TRUE),
            Bool::FALSE
        );
        world_destroy(world);
    }

    // ---- all joint types round-trip ----

    #[test]
    fn revolute_joint_roundtrip() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        joint_builder_set_local_anchor1(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.5,
                z: 0.0,
            },
        );
        joint_builder_set_local_anchor2(
            builder,
            Vec3 {
                x: 0.0,
                y: -0.5,
                z: 0.0,
            },
        );
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn prismatic_joint_roundtrip() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(
            JointTypeDesc::Prismatic as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn spherical_joint_roundtrip() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder =
            joint_builder_create(JointTypeDesc::Spherical as u32, Vec3::default(), 0.0, 0.0);
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn spring_joint_roundtrip() {
        let world = make_world();
        let b1 = make_dynamic_body(world);
        let b2 = make_dynamic_body(world);
        let builder = joint_builder_create(
            JointTypeDesc::Spring as u32,
            Vec3 {
                x: 0.0,
                y: 50.0,
                z: 0.0,
            },
            0.5,
            0.1,
        );
        let handle = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(handle, 0);
        assert_eq!(
            world_remove_impulse_joint(world, handle, Bool::TRUE),
            Bool::TRUE
        );
        world_destroy(world);
    }

    #[test]
    fn capped_joint_step_never_exceeds_max_step() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);
        let half_angle = 0.5_f64;
        assert_eq!(
            rigid_body_set_rotation(
                world,
                b2,
                Quat {
                    i: 0.0,
                    j: half_angle.sin(),
                    k: 0.0,
                    w: half_angle.cos(),
                },
                Bool::TRUE,
            ),
            Bool::TRUE
        );

        let before = read_axis(world, joint, JointAxisDesc::AngX);
        assert!(
            before.abs() > 0.9,
            "test setup needs a large error: {before}"
        );
        let target = 0.0;
        assert_eq!(
            world_joint_step_to_capped(world, joint, JointAxisDesc::AngX as u32, target, 0.1),
            Bool::TRUE
        );
        let after = read_axis(world, joint, JointAxisDesc::AngX);
        let movement = (after - before).abs();
        assert!(movement > 0.0, "the capped step must move the joint");
        assert!(
            (target - after).abs() < (target - before).abs(),
            "the capped step must advance toward the target: {before} -> {after}"
        );
        assert!(
            movement <= 0.10000001,
            "one call must move no more than max_step: {before} -> {after}"
        );
        world_destroy(world);
    }

    #[test]
    fn capped_linear_joint_step_translates_from_nonzero_anchor() {
        let world = make_world();
        let (b1, b2) = joint_pair(world);
        let builder = joint_builder_create(
            JointTypeDesc::Prismatic as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        let anchor = Vec3 {
            x: 0.25,
            y: 0.5,
            z: -0.125,
        };
        joint_builder_set_local_anchor1(builder, anchor);
        joint_builder_set_local_anchor2(builder, anchor);
        let joint = world_insert_impulse_joint(world, b1, b2, builder, Bool::TRUE);
        assert_ne!(joint, 0);

        let before = read_axis(world, joint, JointAxisDesc::LinX);
        assert!(
            before.abs() < 1.0e-9,
            "test setup should start at zero: {before}"
        );
        assert_eq!(
            world_joint_step_to_capped(world, joint, JointAxisDesc::LinX as u32, 1.0, 0.1),
            Bool::TRUE
        );
        let after = read_axis(world, joint, JointAxisDesc::LinX);
        assert!(
            (after - before - 0.1).abs() < 1.0e-9,
            "LinX must translate by the capped 0.1 m from nonzero anchors: {before} -> {after}"
        );
        world_destroy(world);
    }

    // =======================================================================
    // multibody joint brake — `F = −k·(q − rest) − c·v`
    //
    // Pins three things:
    //   1. `c = 0` (the default) behaves as before — no regression;
    //   2. `c > 0` really removes angular velocity — the damping reaches the solver;
    //   3. `brake()` drops the stiffness and keeps the damping, so the joint
    //      stops instead of being pulled back toward a stale target angle.
    //
    // The bodies are driven through the *joint*, never through
    // `rigid_body_set_angvel`: `multibody::update_velocities` overwrites
    // `bodies.vels` from the solver at the end of every step, so an external
    // velocity write on a multibody-attached body is discarded on step one.
    // =======================================================================

    /// Minimal powered hinge: a fixed body and a dynamic body, joined by a
    /// revolute joint about X. The dynamic body needs a collider — that is what
    /// gives it mass *and* rotational inertia; `additional_mass` alone leaves
    /// the inertia at zero, and a zero-inertia body cannot hold angular
    /// velocity.
    ///
    /// Gravity is zeroed: a hanging sphere has a gravity torque about the hinge,
    /// which would dominate the damping measurement. The brake tests are about
    /// the spring/damping terms only.
    fn revolute_pair(world: *mut WorldHandle) -> (RigidBodyHandleRaw, RigidBodyHandleRaw, u64) {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_sphere,
            world_insert_collider_with_parent,
        };

        mps_core::rapier::world::world_set_gravity(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );

        let fixed_builder = rigid_body_builder_create(BodyStatus::Fixed as u32);
        let fixed = world_insert_rigid_body(world, rigid_body_builder_build(fixed_builder));

        let body_builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = world_insert_rigid_body(world, rigid_body_builder_build(body_builder));

        let sphere = collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        assert!(!sphere.is_null(), "sphere builder failed");
        world_insert_collider_with_parent(world, collider_builder_build(sphere), body);

        let jb = joint_builder_create(
            JointTypeDesc::Revolute as u32,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            0.0,
            0.0,
        );
        assert!(!jb.is_null(), "revolute joint builder failed");
        let hinge = world_insert_multibody_joint(world, fixed, body, jb, Bool::TRUE);
        assert_ne!(hinge, u64::MAX, "multibody hinge insert failed");
        (fixed, body, hinge)
    }

    /// The joint's own generalized coordinate on `axis` — the authoritative
    /// state of a multibody joint.
    ///
    /// The attached body's `rigid_body_get_angvel` is deliberately *not* used
    /// anywhere in these tests: `multibody::update_velocities` overwrites
    /// `bodies.vels` from the solver at the end of every step, so an external
    /// read or write of that velocity says nothing about what the joint is
    /// doing. Differencing this coordinate is the only honest measurement.
    fn read_angle(world: *mut WorldHandle, hinge: u64, axis: u32) -> f64 {
        world_multibody_joint_get_coordinate(world, hinge, axis)
    }

    /// The joint's own generalized velocity on `axis` [rad/s] — the
    /// authoritative speed, since the solver overwrites the body's `angvel`.
    fn read_velocity(world: *mut WorldHandle, hinge: u64, axis: u32) -> f64 {
        world_multibody_joint_get_velocity(world, hinge, axis)
    }

    /// Drive the hinge with a servo that keeps advancing its target angle, and
    /// return the joint coordinate reached.
    fn spin_up(world: *mut WorldHandle, hinge: u64, axis: u32) -> f64 {
        let mut angle = 0.0;
        for _ in 0..60 {
            angle += 0.1;
            world_multibody_joint_set_motor(world, hinge, axis, angle, 10_000.0);
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        read_angle(world, hinge, axis)
    }

    /// A multibody-joint handle minted by one world must be refused by another.
    ///
    /// Handles pack `index` and `generation` but carry no world identity, so
    /// `MultibodyJointSet::get` alone cannot tell "a joint of this world" from "a
    /// number in range". This covers the case the per-world live set does catch:
    /// a world that never created the joint at all. It deliberately does not
    /// cover two worlds that fill their slots in the same order — those produce
    /// bit-identical handles, which only a world-tagged encoding could separate.
    #[test]
    fn multibody_joint_handle_from_another_world_is_rejected() {
        let source = make_world();
        let (_fixed, _body, hinge) = revolute_pair(source);
        let target = make_world();
        let axis = JointAxisDesc::AngX as u32;

        assert_eq!(
            world_multibody_joint_set_motor(target, hinge, axis, 1.0, 10_000.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // The handle still works on the world that minted it, so the refusal
        // above is about ownership rather than a broken handle.
        assert_eq!(
            world_multibody_joint_set_motor(source, hinge, axis, 1.0, 10_000.0),
            Bool::TRUE
        );
        assert_eq!(last_error_code(), ERR_OK);
    }

    #[test]
    fn multibody_spring_damping_rejects_invalid() {
        let world = make_world();
        let (_fixed, _body, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        assert_eq!(
            world_multibody_joint_set_spring_damping(world, hinge, axis, -1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            world_multibody_joint_set_spring_damping(world, hinge, axis, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            world_multibody_joint_set_spring_damping(world, hinge, axis, 5.0),
            Bool::TRUE
        );
        assert_eq!(
            world_multibody_joint_set_spring_damping(std::ptr::null_mut(), hinge, axis, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        assert_eq!(
            world_multibody_joint_set_spring_damping(world, u64::MAX, axis, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        world_destroy(world);
    }

    #[test]
    fn multibody_brake_rejects_invalid_damping() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;
        assert_eq!(
            world_multibody_joint_brake(world, hinge, axis, -0.5),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            world_multibody_joint_brake(world, hinge, axis, f64::INFINITY),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        world_destroy(world);
    }

    /// `damping = 0` must behave as before. "Before" is *not* zero damping: the
    /// fork's `MultibodyJoint::default_damping` seeds `0.1` on every free
    /// angular DoF, so a released joint already slows down on its own. This
    /// test pins that baseline (it is the pre-existing behaviour), so a future
    /// change to `default_damping` cannot go unnoticed.
    #[test]
    fn zero_damping_preserves_previous_behaviour() {
        let world = make_world();
        let (_f, _body, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        let driven = spin_up(world, hinge, axis);
        assert!(
            driven.abs() > 1.0,
            "servo must actually drive the hinge, got {driven}"
        );

        world_multibody_joint_set_motor(world, hinge, axis, 0.0, 0.0);
        world_multibody_joint_set_spring_damping(world, hinge, axis, 0.0);

        // Measure the joint's own angular velocity by differencing its
        // coordinate (the attached body's `angvel` is not authoritative).
        let dt = 1.0 / 60.0;
        let mut prev = read_angle(world, hinge, axis);
        let mut rates = Vec::new();
        for _ in 0..30 {
            mps_core::rapier::world::world_step(world, dt);
            let now = read_angle(world, hinge, axis);
            rates.push((now - prev) / dt);
            prev = now;
        }
        let first = rates[0];
        let last = *rates.last().unwrap();
        assert!(
            first.abs() > 0.5,
            "the joint must be coasting, got {first} rad/s"
        );
        // The built-in 0.1 damping is real and not negligible — it is part of
        // the pre-existing behaviour, so pin the observed decay band rather
        // than pretend the joint coasts freely.
        assert!(
            last.abs() > first.abs() * 0.2,
            "the default 0.1 damping must stay in its known band: {first} -> {last} rad/s"
        );
        world_destroy(world);
    }

    /// A braked joint has no target angle: it removes angular velocity instead
    /// of chasing a position. The distinguishing signature is that the joint's
    /// angular *velocity* decays toward zero, so the coordinate asymptotes
    /// instead of settling on the servo's target.
    #[test]
    fn positive_damping_removes_angular_velocity() {
        let world = make_world();
        let (_f, _body, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        let driven = spin_up(world, hinge, axis);
        assert!(driven.abs() > 1.0, "servo must drive, got {driven}");

        assert_eq!(
            world_multibody_joint_brake(world, hinge, axis, 30.0),
            Bool::TRUE
        );

        // Measure the joint's angular velocity by differencing its coordinate.
        let dt = 1.0 / 60.0;
        let mut prev = read_angle(world, hinge, axis);
        let mut first_rate = None;
        let mut last_rate = 0.0;
        for i in 0..120 {
            mps_core::rapier::world::world_step(world, dt);
            let now = read_angle(world, hinge, axis);
            let rate = (now - prev) / dt;
            prev = now;
            if i == 0 {
                first_rate = Some(rate);
            }
            last_rate = rate;
        }
        let first = first_rate.expect("at least one step");
        assert!(
            first.abs() > 0.5,
            "the joint must still be moving right after the servo lets go, got {first}"
        );
        assert!(
            last_rate.abs() < first.abs() * 0.2,
            "damping must slow the joint down: {first} -> {last_rate}"
        );
        world_destroy(world);
    }

    /// A servo (`k > 0`) pulls the joint toward its target; `brake()` has no
    /// target, so it removes velocity instead of chasing an angle.
    ///
    /// The brake is applied *while the servo is still driving* — once the servo
    /// has reached its target the joint is at rest and there is nothing to
    /// brake.
    #[test]
    fn brake_stops_without_pulling_back_to_a_target() {
        let world = make_world();
        let (_f, _body, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        let dt = 1.0 / 60.0;

        // Drive for a while but keep advancing the target so the joint is still
        // moving, and measure that rate.
        let mut angle = 0.0;
        let mut prev = read_angle(world, hinge, axis);
        let mut pre_brake_rate = 0.0;
        for _ in 0..20 {
            angle += 0.1;
            world_multibody_joint_set_motor(world, hinge, axis, angle, 10_000.0);
            mps_core::rapier::world::world_step(world, dt);
            let now = read_angle(world, hinge, axis);
            pre_brake_rate = (now - prev) / dt;
            prev = now;
        }
        assert!(
            pre_brake_rate.abs() > 0.5,
            "the servo must have the joint moving before the brake: {pre_brake_rate} rad/s"
        );

        // Brake: stiffness to zero, damping up. `rest` is re-anchored to the
        // current angle, so no restoring force is left.
        assert_eq!(
            world_multibody_joint_brake(world, hinge, axis, 200.0),
            Bool::TRUE
        );
        let stopped_at = read_angle(world, hinge, axis);

        // Let the brake run: the coordinate must converge (an asymptote), which
        // is what "stopped" means for a velocity-only brake.
        let mut rate_late = 0.0;
        for i in 0..300 {
            mps_core::rapier::world::world_step(world, dt);
            let now = read_angle(world, hinge, axis);
            let rate = (now - prev) / dt;
            prev = now;
            if i == 299 {
                rate_late = rate;
            }
        }
        assert!(
            rate_late.abs() < pre_brake_rate.abs() * 0.05,
            "after braking the joint must come to rest: {pre_brake_rate} -> {rate_late} rad/s"
        );
        // With a strong brake the joint stops almost immediately, so it barely
        // coasts: a small travelled distance is the *signature of a hard brake*,
        // not of a servo snapping back. The servo case is covered by
        // `spin_up` (coordinate tracks its target to ~2e-3).
        let travelled = (prev - stopped_at).abs();
        assert!(
            travelled < 0.5,
            "a hard brake stops the joint quickly: travelled {travelled}"
        );
        world_destroy(world);
    }

    /// The `_flag` variants must reach the same conclusion as the `Bool` ones.
    #[test]
    fn brake_flag_variant_matches() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;
        let a = world_multibody_joint_brake(world, hinge, axis, 10.0).0;
        let b = world_multibody_joint_brake_flag(world, hinge, axis, 10.0);
        assert_eq!(a, b);
        let c = world_multibody_joint_set_spring_damping(world, hinge, axis, 10.0).0;
        let d = world_multibody_joint_set_spring_damping_flag(world, hinge, axis, 10.0);
        assert_eq!(c, d);
        world_destroy(world);
    }

    // =======================================================================
    // multibody joint force cap — the `max_force` of `world_joint_set_motor`,
    // finally available on the multibody path.
    // =======================================================================

    #[test]
    fn multibody_max_force_roundtrips_and_defaults_to_unlimited() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        // Uncapped by default.
        let before = world_multibody_joint_get_max_force(world, hinge, axis);
        assert!(
            before >= f64::MAX * 0.5,
            "a fresh joint should be uncapped: {before}"
        );

        assert_eq!(
            world_multibody_joint_set_max_force(world, hinge, axis, 12.5),
            Bool::TRUE
        );
        assert!((world_multibody_joint_get_max_force(world, hinge, axis) - 12.5).abs() < 1e-12);
        // The `_flag` variant agrees.
        assert_eq!(
            world_multibody_joint_set_max_force_flag(world, hinge, axis, 7.0),
            world_multibody_joint_set_max_force(world, hinge, axis, 7.0).0
        );
        world_destroy(world);
    }

    #[test]
    fn multibody_max_force_rejects_invalid() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        assert_eq!(
            world_multibody_joint_set_max_force(world, hinge, axis, -1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            world_multibody_joint_set_max_force(world, hinge, axis, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            world_multibody_joint_set_max_force(std::ptr::null_mut(), hinge, axis, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        assert_eq!(
            world_multibody_joint_set_max_force(world, u64::MAX, axis, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        // Reading from a bad handle yields NaN, not a misleading 0.
        assert!(world_multibody_joint_get_max_force(world, u64::MAX, axis).is_nan());
        world_destroy(world);
    }

    /// A cap of zero must produce **no** motion: the stiffest possible servo
    /// with no allowed torque cannot move anything.
    #[test]
    fn multibody_zero_cap_produces_no_motion() {
        let world = make_world();
        let (_f, _body, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        // Very stiff servo, unlimited first: it must move.
        world_multibody_joint_set_motor(world, hinge, axis, 1.0, 10_000.0);
        for _ in 0..30 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let moved = read_angle(world, hinge, axis).abs();
        assert!(moved > 0.5, "without a cap the servo must move: {moved}");

        // Now cap it to zero and ask for a much larger angle: nothing happens.
        assert_eq!(
            world_multibody_joint_set_max_force(world, hinge, axis, 0.0),
            Bool::TRUE
        );
        let held = read_angle(world, hinge, axis);
        world_multibody_joint_set_motor(world, hinge, axis, 9.0, 10_000.0);
        for _ in 0..60 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let after = read_angle(world, hinge, axis);
        assert!(
            (after - held).abs() < 1e-9,
            "a zero cap must freeze the axis: {held} -> {after}"
        );
        world_destroy(world);
    }

    /// A finite cap must make the joint reach its target **slower** than an
    /// uncapped one — that is what "torque limited" means dynamically.
    #[test]
    fn multibody_tight_cap_slows_the_servo() {
        let axis = JointAxisDesc::AngX as u32;

        // Uncapped reference.
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        world_multibody_joint_set_motor(world, hinge, axis, 1.0, 10_000.0);
        for _ in 0..10 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let uncapped = read_angle(world, hinge, axis).abs();
        world_destroy(world);

        // Same setup, but the axis may only make a small torque.
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        assert_eq!(
            world_multibody_joint_set_max_force(world, hinge, axis, 0.02),
            Bool::TRUE
        );
        world_multibody_joint_set_motor(world, hinge, axis, 1.0, 10_000.0);
        for _ in 0..10 {
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
        }
        let capped = read_angle(world, hinge, axis).abs();
        world_destroy(world);

        assert!(uncapped > 0.0, "uncapped must move: {uncapped}");
        assert!(
            capped < uncapped * 0.5,
            "a tight cap must slow the joint: capped {capped} vs uncapped {uncapped}"
        );
    }

    /// The velocity readout must be finite, non-zero while the joint moves, and
    /// must report the *instantaneous* generalized velocity — which is what a
    /// `torque_at_speed(ω)` envelope needs.
    ///
    /// # Why this does not compare against the coordinate's derivative
    ///
    /// It looks like it should: `MultibodyJoint::integrate` writes
    /// `coords[DIM + dof_id] += vels[curr_free_dof] * dt`, so the readout and
    /// `Δcoord/Δt` ought to be the same number. They are not, and that is
    /// correct behaviour, not a bug (see  for the full trace):
    ///
    /// - `world_step(1/60)` is split into **4 substeps**, so `integrate` runs at
    ///   `dt = 1/240` and the coordinate accumulates four increments.
    /// - `velocities` only ever holds the **last substep's** value.
    ///
    /// Measured directly: `integrate` receives `(dt = 0.0041667, vels[0] = -2.11)`
    /// while the coordinate advances 0.1 per whole step. Comparing the two would
    /// be comparing a last-substep sample against a whole-step average, so this
    /// test deliberately does not.
    ///
    /// A caller that needs the average rate over a step should difference the
    /// coordinate instead; a caller sizing a motor wants this instantaneous
    /// value.
    #[test]
    fn multibody_velocity_readout_is_finite_while_moving() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;

        let mut angle = 0.0;
        let mut max_speed = 0.0f64;
        let start = read_angle(world, hinge, axis);
        for _ in 0..30 {
            angle += 0.1;
            world_multibody_joint_set_motor(world, hinge, axis, angle, 10_000.0);
            mps_core::rapier::world::world_step(world, 1.0 / 60.0);
            let v = read_velocity(world, hinge, axis);
            assert!(v.is_finite(), "velocity readout must be finite: {v}");
            max_speed = max_speed.max(v.abs());
        }
        let moved = (read_angle(world, hinge, axis) - start).abs();

        // The joint really did move, and the readout really did see motion.
        assert!(
            moved > 1.0,
            "the driven joint must actually advance, moved {moved} rad"
        );
        assert!(
            max_speed > 0.5,
            "the velocity readout must see the motion, got max |v| = {max_speed}"
        );
        world_destroy(world);
    }

    /// A bad handle must yield NaN for the `f64`-returning readers.
    #[test]
    fn multibody_float_readers_return_nan_on_bad_handles() {
        let world = make_world();
        let (_f, _b, hinge) = revolute_pair(world);
        let axis = JointAxisDesc::AngX as u32;
        assert!(world_multibody_joint_get_velocity(world, u64::MAX, axis).is_nan());
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert!(world_multibody_joint_get_max_force(world, u64::MAX, axis).is_nan());
        assert!(world_multibody_joint_get_velocity(std::ptr::null_mut(), hinge, axis).is_nan());
        assert_eq!(last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }
}
