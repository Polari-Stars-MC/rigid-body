#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::BodyStatus;
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::world::*;

    #[test]
    fn integration_parameters_and_body_batch_updates_work() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());
        assert_eq!(
            world_set_integration_parameters(world, 1.0 / 120.0, 8, 2),
            Bool::TRUE
        );

        let mut params = [0.0; 3];
        assert_eq!(
            world_get_integration_parameters(world, params.as_mut_ptr(), params.len() as u32),
            3
        );
        assert_eq!(params[1], 8.0);
        assert_eq!(params[2], 2.0);

        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);

        let handles = [handle];
        let poses = [1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(
            world_update_body_poses(world, handles.as_ptr(), poses.as_ptr(), 1, Bool::TRUE),
            1
        );
        let velocities = [4.0, 5.0, 6.0, 0.1, 0.2, 0.3];
        assert_eq!(
            world_update_body_velocities(
                world,
                handles.as_ptr(),
                velocities.as_ptr(),
                1,
                Bool::TRUE
            ),
            1
        );

        let pos = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!((pos.x, pos.y, pos.z), (1.0, 2.0, 3.0));

        world_destroy(world);
    }

    /// `world_update_body_poses_behind` must produce exactly the same world as
    /// the serial `world_update_body_poses`: same count (duplicates counted per
    /// entry), same last-wins duplicate semantics, same NaN/stale-handle skips.
    #[test]
    fn body_pose_update_behind_matches_serial() {
        const N: usize = 130; // >= PAR_MIN_ITEMS, so the behind write is parallel

        fn snapshot(world: *mut WorldHandle) -> Vec<(u64, [f64; 3], [f64; 3])> {
            // SAFETY: test owns the world and no step/mutation is concurrent.
            let w = unsafe { &(*world).inner };
            w.bodies
                .iter()
                .map(|(handle, body)| {
                    let t = body.translation();
                    let v = body.linvel();
                    (
                        handle.into_raw_parts().0 as u64,
                        [t.x, t.y, t.z],
                        [v.x, v.y, v.z],
                    )
                })
                .collect()
        }

        let build = || {
            let world = world_create(Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            });
            assert!(!world.is_null());
            let mut handles = Vec::with_capacity(N);
            for _ in 0..N {
                let builder = mps_core::rapier::rigid_body::rigid_body_builder_create(
                    BodyStatus::Dynamic as u32,
                );
                let mem = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
                handles.push(mps_core::rapier::rigid_body::world_insert_rigid_body(
                    world, mem,
                ));
            }
            (world, handles)
        };

        let (world_a, handles) = build();
        let (world_b, _) = build();

        // N valid entries + one duplicate (last wins) + one NaN + one stale handle.
        let count = N + 3;
        let mut in_handles = Vec::with_capacity(count);
        let mut in_values = vec![0.0f64; count * 7];
        for i in 0..N {
            in_handles.push(handles[i]);
            let v = &mut in_values[i * 7..i * 7 + 7];
            v[0] = i as f64;
            v[1] = 100.0 + i as f64;
            v[2] = -(i as f64);
            v[6] = 1.0;
        }
        in_handles.push(handles[5]);
        in_values[N * 7..N * 7 + 7].copy_from_slice(&[7.0, 8.0, 9.0, 0.0, 0.0, 0.0, 1.0]);
        in_handles.push(handles[7]);
        in_values[(N + 1) * 7..(N + 1) * 7 + 7].copy_from_slice(&[
            f64::NAN,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0,
        ]);
        in_handles.push(u64::MAX); // stale packed handle
        in_values[(N + 2) * 7..(N + 2) * 7 + 7]
            .copy_from_slice(&[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]);

        let serial = world_update_body_poses(
            world_a,
            in_handles.as_ptr(),
            in_values.as_ptr(),
            count as u32,
            Bool::TRUE,
        );
        let behind = world_update_body_poses_behind(
            world_b,
            in_handles.as_ptr(),
            in_values.as_ptr(),
            count as u32,
            Bool::TRUE,
        );
        assert_eq!(serial, behind);
        assert_eq!(serial, (N + 1) as u32); // N unique + duplicate; NaN/stale skipped

        let va = snapshot(world_a);
        let vb = snapshot(world_b);
        assert_eq!(va, vb, "pose/velocity payload must match");
        assert_eq!(va[5].1[0], 7.0, "duplicate must be last-wins");
        assert_eq!(va[5].1[1], 8.0);
        assert_eq!(va[7].1[0], 7.0, "NaN entry must be skipped, original kept");
        assert_eq!(va[7].1[1], 107.0);

        // Single-entry update exercises the serial fallback of `_behind`.
        let one_handle = [handles[0]];
        let one_values = [42.0, 43.0, 44.0, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(
            world_update_body_poses(
                world_a,
                one_handle.as_ptr(),
                one_values.as_ptr(),
                1,
                Bool::TRUE
            ),
            1
        );
        assert_eq!(
            world_update_body_poses_behind(
                world_b,
                one_handle.as_ptr(),
                one_values.as_ptr(),
                1,
                Bool::TRUE
            ),
            1
        );
        let va = snapshot(world_a);
        let vb = snapshot(world_b);
        assert_eq!(va, vb);

        // Invalid arguments.
        assert_eq!(
            world_update_body_poses_behind(
                world_b,
                std::ptr::null(),
                one_values.as_ptr(),
                1,
                Bool::TRUE
            ),
            0
        );
        assert_eq!(
            world_update_body_poses_behind(
                world_b,
                one_handle.as_ptr(),
                one_values.as_ptr(),
                0,
                Bool::TRUE
            ),
            0
        );

        world_destroy(world_a);
        world_destroy(world_b);
    }

    /// Batch `(handle, point, force)` application: finite entries with live
    /// dynamic handles accumulate on `user_force`; NaN/stale entries are skipped.
    #[test]
    fn batch_add_forces_at_points_accumulates() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let mut handles = Vec::new();
        for _ in 0..3 {
            let builder =
                mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
            let mem = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
            handles.push(mps_core::rapier::rigid_body::world_insert_rigid_body(
                world, mem,
            ));
        }

        let requests = [
            ForceAtPointRequest {
                handle: handles[0],
                point: Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
                force: Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
            ForceAtPointRequest {
                handle: handles[1],
                point: Vec3::default(),
                force: Vec3 {
                    x: 0.0,
                    y: 4.0,
                    z: 0.0,
                },
            },
            ForceAtPointRequest {
                handle: handles[2],
                point: Vec3::default(),
                force: Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0,
                },
            },
            ForceAtPointRequest {
                handle: u64::MAX, // stale packed handle
                point: Vec3::default(),
                force: Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
            },
        ];
        let updated = world_batch_add_forces_at_points(
            world,
            requests.as_ptr(),
            requests.len() as u32,
            Bool::TRUE,
        );
        assert_eq!(updated, 2);

        let f0 = mps_core::rapier::rigid_body::rigid_body_get_force(world, handles[0]);
        assert_eq!((f0.x, f0.y, f0.z), (10.0, 0.0, 0.0));
        let f1 = mps_core::rapier::rigid_body::rigid_body_get_force(world, handles[1]);
        assert_eq!((f1.x, f1.y, f1.z), (0.0, 4.0, 0.0));
        // The NaN/stale targets stay untouched.
        let f2 = mps_core::rapier::rigid_body::rigid_body_get_force(world, handles[2]);
        assert_eq!((f2.x, f2.y, f2.z), (0.0, 0.0, 0.0));

        assert_eq!(
            world_batch_add_forces_at_points(
                std::ptr::null_mut(),
                requests.as_ptr(),
                1,
                Bool::TRUE
            ),
            0
        );
        assert_eq!(
            world_batch_add_forces_at_points(world, std::ptr::null(), 1, Bool::TRUE),
            0
        );
        assert_eq!(
            world_batch_add_forces_at_points(world, requests.as_ptr(), 0, Bool::TRUE),
            0
        );

        world_destroy(world);
    }

    /// The two after-step clear flags are independent: force-only clears linear
    /// accumulation after the step but keeps torque, and vice versa.
    #[test]
    fn after_step_force_torque_clear_flags() {
        fn build(clear_force: bool, clear_torque: bool) -> (*mut WorldHandle, u64) {
            let world = world_create(Vec3::default());
            assert!(!world.is_null());
            let builder =
                mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
            let mem = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
            let body = mps_core::rapier::rigid_body::world_insert_rigid_body(world, mem);
            // A ball collider gives the body real inertia so torque can spin it.
            let collider = mps_core::rapier::collider::collider_builder_build(
                mps_core::rapier::collider::collider_builder_create_sphere(Sphere {
                    center: Vec3::default(),
                    radius: 0.5,
                }),
            );
            mps_core::rapier::collider::world_insert_collider_with_parent(world, collider, body);

            assert_eq!(
                world_get_clear_user_force_after_step(world),
                Bool::TRUE,
                "force after-step clear defaults to true (legacy behaviour)"
            );
            assert_eq!(
                world_get_clear_user_torque_after_step(world),
                Bool::FALSE,
                "torque after-step clear defaults to false (legacy behaviour)"
            );
            assert_eq!(
                world_set_clear_user_force_after_step(world, Bool::from(clear_force)),
                Bool::TRUE
            );
            assert_eq!(
                world_set_clear_user_torque_after_step(world, Bool::from(clear_torque)),
                Bool::TRUE
            );
            assert_eq!(
                world_get_clear_user_force_after_step(world),
                Bool::from(clear_force)
            );
            assert_eq!(
                world_get_clear_user_torque_after_step(world),
                Bool::from(clear_torque)
            );
            (world, body)
        }

        fn step_with_force_and_torque(world: *mut WorldHandle, body: u64) {
            assert_eq!(
                mps_core::rapier::rigid_body::rigid_body_add_force(
                    world,
                    body,
                    Vec3 {
                        x: 10.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    Bool::TRUE,
                ),
                Bool::TRUE
            );
            assert_eq!(
                mps_core::rapier::rigid_body::rigid_body_add_torque(
                    world,
                    body,
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 5.0,
                    },
                    Bool::TRUE,
                ),
                Bool::TRUE
            );
            world_step(world, 1.0 / 60.0);
        }

        // Both clear flags off: force/torque are integrated and then persist.
        let (legacy, body) = build(false, false);
        step_with_force_and_torque(legacy, body);
        let lv1 = mps_core::rapier::rigid_body::rigid_body_get_linvel(legacy, body);
        let av1 = mps_core::rapier::rigid_body::rigid_body_get_angvel(legacy, body);
        assert!(
            lv1.x > 0.01,
            "force must accelerate during the step: {lv1:?}"
        );
        assert!(av1.z > 0.01, "torque must spin during the step: {av1:?}");
        let force = mps_core::rapier::rigid_body::rigid_body_get_force(legacy, body);
        assert!(force.x > 0.0, "force must survive when the flag is off");
        // A second step without re-adding keeps accelerating on the retained force.
        world_step(legacy, 1.0 / 60.0);
        let lv2 = mps_core::rapier::rigid_body::rigid_body_get_linvel(legacy, body);
        let av2 = mps_core::rapier::rigid_body::rigid_body_get_angvel(legacy, body);
        assert!(lv2.x > lv1.x, "retained force must keep accelerating");
        assert!(av2.z > av1.z, "retained torque must keep spinning");
        world_destroy(legacy);

        // Force cleared after step, torque retained.
        let (force_clear, body) = build(true, false);
        step_with_force_and_torque(force_clear, body);
        let lv1 = mps_core::rapier::rigid_body::rigid_body_get_linvel(force_clear, body);
        let av1 = mps_core::rapier::rigid_body::rigid_body_get_angvel(force_clear, body);
        assert!(lv1.x > 0.01, "force must act before being cleared: {lv1:?}");
        assert!(av1.z > 0.01, "torque flag is independent: {av1:?}");
        let force = mps_core::rapier::rigid_body::rigid_body_get_force(force_clear, body);
        assert_eq!(force.x, 0.0, "force must be cleared after the step");
        world_step(force_clear, 1.0 / 60.0);
        let lv2 = mps_core::rapier::rigid_body::rigid_body_get_linvel(force_clear, body);
        let av2 = mps_core::rapier::rigid_body::rigid_body_get_angvel(force_clear, body);
        assert!(
            (lv2.x - lv1.x).abs() < 1.0e-12,
            "cleared force must not accelerate the next step"
        );
        assert!(av2.z > av1.z, "retained torque must keep spinning");
        world_destroy(force_clear);

        // Torque cleared after step, force retained.
        let (torque_clear, body) = build(false, true);
        step_with_force_and_torque(torque_clear, body);
        let lv1 = mps_core::rapier::rigid_body::rigid_body_get_linvel(torque_clear, body);
        let av1 = mps_core::rapier::rigid_body::rigid_body_get_angvel(torque_clear, body);
        assert!(lv1.x > 0.01, "force flag is independent: {lv1:?}");
        assert!(
            av1.z > 0.01,
            "torque must act before being cleared: {av1:?}"
        );
        world_step(torque_clear, 1.0 / 60.0);
        let lv2 = mps_core::rapier::rigid_body::rigid_body_get_linvel(torque_clear, body);
        let av2 = mps_core::rapier::rigid_body::rigid_body_get_angvel(torque_clear, body);
        assert!(lv2.x > lv1.x, "retained force must keep accelerating");
        assert!(
            (av2.z - av1.z).abs() < 1.0e-12,
            "cleared torque must not spin the next step"
        );
        world_destroy(torque_clear);
    }

    #[test]
    fn double_buffer_allocates_read_region() {
        const MIN_DATA: u64 = 8 * 192 + 8 * 176 + 4 * 160;
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_double_buffer_create(world, 4096), Bool::TRUE);
        assert_eq!(
            world_double_buffer_size(world),
            8 * 192 + 8 * 176 + 4 * 160 + 4096
        );
        assert_eq!(world_double_buffer_ring_size(world), 4096);
        assert_eq!(world_double_buffer_body_capacity(world), 8);
        assert_eq!(world_double_buffer_collider_capacity(world), 8);
        assert_eq!(world_double_buffer_joint_capacity(world), 4);
        assert_eq!(world_double_buffer_collider_offset(world), 8 * 112);
        assert_eq!(
            world_double_buffer_joint_offset(world),
            8 * 112 + 8 * 64 + 8 * 80 + 8 * 112
        );
        assert_eq!(world_double_buffer_ring_offset(world), MIN_DATA);

        let read = world_double_buffer_read_address(world);
        assert_ne!(read, 0);
        assert_eq!(read % 64, 0);
        let byte = unsafe { (read as *const u8).read_unaligned() };
        assert_eq!(byte, 0);
        unsafe { (read as *mut u8).write_unaligned(0xAB) };

        // Adding bodies grows capacity by powers of two and keeps the ring.
        let mut handles = Vec::new();
        for _ in 0..17 {
            let builder =
                mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
            let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
            handles.push(mps_core::rapier::rigid_body::world_insert_rigid_body(
                world, body,
            ));
        }
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        assert_eq!(world_double_buffer_body_capacity(world), 32);
        assert_eq!(world_double_buffer_ring_size(world), 4096);
        assert_eq!(
            world_double_buffer_size(world),
            32 * 192 + 8 * 176 + 4 * 160 + 4096
        );

        // Removing bodies shrinks one step to half once count is at most 1/4 capacity.
        for handle in handles.drain(..9) {
            assert_eq!(
                mps_core::rapier::rigid_body::world_remove_rigid_body(world, handle, Bool::TRUE),
                Bool::TRUE
            );
        }
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        assert_eq!(world_double_buffer_body_capacity(world), 16);
        assert_eq!(
            world_double_buffer_size(world),
            16 * 192 + 8 * 176 + 4 * 160 + 4096
        );

        // Removing the rest shrinks all the way in one check (count 0 -> min).
        for handle in handles.drain(..) {
            mps_core::rapier::rigid_body::world_remove_rigid_body(world, handle, Bool::TRUE);
        }
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        assert_eq!(world_double_buffer_body_capacity(world), 8);
        assert_eq!(world_double_buffer_size(world), MIN_DATA + 4096);
        world_destroy(world);
    }

    #[test]
    fn double_buffer_writes_hot_and_cold_after_step() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_double_buffer_create(world, 256), Bool::TRUE);

        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 5.0,
                y: 6.0,
                z: 7.0,
            },
        );
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);

        world_step(world, 1.0 / 60.0);
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        let read = world_double_buffer_read_address(world) as *const u8;
        assert_ne!(read as u64, 0);
        // Body hot starts at region offset 0: x, y, z.
        let x = unsafe { read.cast::<f64>().read_unaligned() };
        let y = unsafe { read.add(8).cast::<f64>().read_unaligned() };
        let z = unsafe { read.add(16).cast::<f64>().read_unaligned() };
        assert!((x - 5.0).abs() < 1e-12);
        assert!((y - 6.0).abs() < 1e-12);
        assert!((z - 7.0).abs() < 1e-12);

        // Cold body section: body_hot(8*112) + collider_hot(8*64).
        let body_cold = 8 * 112 + 8 * 64;
        let updated = unsafe { *read.add(body_cold) };
        assert_eq!(updated, 1, "first frame must mark cold data updated");
        let cold_handle = unsafe { read.add(body_cold + 8).cast::<u64>().read_unaligned() };
        assert_eq!(cold_handle, handle);

        // Nothing cold changed: the next frame must clear the update flag.
        world_step(world, 1.0 / 60.0);
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        let read = world_double_buffer_read_address(world) as *const u8;
        let updated = unsafe { *read.add(body_cold) };
        assert_eq!(updated, 0, "unchanged cold data must not be marked updated");

        world_destroy(world);
    }

    #[test]
    fn double_buffer_layout_matches_rapier() {
        use mps_core::rapier::ffi::Sphere;

        fn f64_at(base: *const u8, offset: usize) -> f64 {
            unsafe { base.add(offset).cast::<f64>().read_unaligned() }
        }
        fn u32_at(base: *const u8, offset: usize) -> u32 {
            unsafe { base.add(offset).cast::<u32>().read_unaligned() }
        }
        fn u64_at(base: *const u8, offset: usize) -> u64 {
            unsafe { base.add(offset).cast::<u64>().read_unaligned() }
        }
        fn u128_at(base: *const u8, offset: usize) -> u128 {
            unsafe { base.add(offset).cast::<u128>().read_unaligned() }
        }

        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_double_buffer_create(world, 512), Bool::TRUE);

        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_rotation(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_linvel(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_angvel(
            builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        mps_core::rapier::rigid_body::rigid_body_builder_set_linear_damping(builder, 0.5);
        mps_core::rapier::rigid_body::rigid_body_builder_set_angular_damping(builder, 0.6);
        mps_core::rapier::rigid_body::rigid_body_builder_set_gravity_scale(builder, 0.7);
        let user_low = 0x1122_3344_5566_7788u64;
        let user_high = 0x99aa_bbcc_ddee_ff00u64;
        mps_core::rapier::rigid_body::rigid_body_builder_set_user_data(
            builder, user_low, user_high,
        );
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let body_handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(body_handle, 0);

        let cb = mps_core::rapier::collider::collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        mps_core::rapier::collider::collider_builder_set_friction(cb, 0.4);
        mps_core::rapier::collider::collider_builder_set_restitution(cb, 0.3);
        mps_core::rapier::collider::collider_builder_set_density(cb, 2.0);
        mps_core::rapier::collider::collider_builder_set_sensor(cb, Bool::FALSE);
        let collider = mps_core::rapier::collider::collider_builder_build(cb);
        let collider_handle = mps_core::rapier::collider::world_insert_collider_with_parent(
            world,
            collider,
            body_handle,
        );
        assert_ne!(collider_handle, 0);

        world_step(world, 1.0 / 60.0);
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);

        let read = world_double_buffer_read_address(world) as *const u8;
        let collider_hot = world_double_buffer_collider_offset(world) as usize;
        let body_cold = world_double_buffer_body_cold_offset(world) as usize;
        let collider_cold = world_double_buffer_collider_cold_offset(world) as usize;

        // Body hot: X/Y/Z, identity quat, linvel, angvel, type, flags.
        assert!(
            (f64_at(read, 0) - 1.0).abs() < 1e-12,
            "x={}",
            f64_at(read, 0)
        );
        assert!((f64_at(read, 8) - 2.0).abs() < 1e-12);
        assert!((f64_at(read, 16) - 3.0).abs() < 1e-12);
        assert!((f64_at(read, 24)).abs() < 1e-12);
        assert!((f64_at(read, 32)).abs() < 1e-12);
        assert!((f64_at(read, 40)).abs() < 1e-12);
        assert!((f64_at(read, 48) - 1.0).abs() < 1e-12);
        assert!(f64_at(read, 56).abs() < 1e-12);
        assert!(f64_at(read, 64).abs() < 1e-12);
        assert!(f64_at(read, 72).abs() < 1e-12);
        assert!(f64_at(read, 80).abs() < 1e-12);
        assert!(f64_at(read, 88).abs() < 1e-12);
        assert!(f64_at(read, 96).abs() < 1e-12);
        assert_eq!(u32_at(read, 104), 0, "dynamic body type");
        assert_ne!(u32_at(read, 108) & 2, 0, "enabled flag");

        // Body cold.
        assert_eq!(unsafe { *read.add(body_cold) }, 1);
        assert_ne!(u64_at(read, body_cold + 8), 0);
        let mass = f64_at(read, body_cold + 16);
        assert!(mass > 0.0, "body mass was {mass}");
        assert!((f64_at(read, body_cold + 24) - 1.0 / mass).abs() < 1e-12);
        assert!((f64_at(read, body_cold + 32) - 0.5).abs() < 1e-12);
        assert!((f64_at(read, body_cold + 40) - 0.6).abs() < 1e-12);
        assert!((f64_at(read, body_cold + 48) - 0.7).abs() < 1e-12);
        let expected_data = ((user_high as u128) << 64) | user_low as u128;
        assert_eq!(u128_at(read, body_cold + 64), expected_data);

        // Collider hot: pose + handle.
        assert!((f64_at(read, collider_hot + 0) - 1.0).abs() < 1e-12);
        assert!((f64_at(read, collider_hot + 8) - 2.0).abs() < 1e-12);
        assert!((f64_at(read, collider_hot + 16) - 3.0).abs() < 1e-12);
        assert_ne!(u64_at(read, collider_hot + 56), 0);

        // Collider cold: parent, friction, restitution, density, flags.
        assert_eq!(unsafe { *read.add(collider_cold) }, 1);
        assert_ne!(u64_at(read, collider_cold + 8), 0, "parent handle");
        assert!((f64_at(read, collider_cold + 16) - 0.4).abs() < 1e-12);
        assert!((f64_at(read, collider_cold + 24) - 0.3).abs() < 1e-12);
        assert!((f64_at(read, collider_cold + 32) - 2.0).abs() < 1e-12);
        assert_eq!(u32_at(read, collider_cold + 64) & 1, 0, "not sensor");

        // No world change: next refresh must clear both cold flags.
        assert_eq!(world_double_buffer_refresh_read(world), Bool::TRUE);
        let read = world_double_buffer_read_address(world) as *const u8;
        assert_eq!(unsafe { *read.add(body_cold) }, 0);
        assert_eq!(unsafe { *read.add(collider_cold) }, 0);

        world_destroy(world);
    }

    #[test]
    fn command_ring_reads_slots_serially() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let body_handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(body_handle, 0);
        assert_eq!(world_double_buffer_create(world, 512), Bool::TRUE);
        let write = world_double_buffer_write_address(world) as *mut u8;
        assert_ne!(write as u64, 0);

        // Two RIGID_BODY_SET_TRANSLATION commands.
        for (i, xyz) in [(0usize, [1.0, 2.0, 3.0]), (1, [4.0, 5.0, 6.0])] {
            let slot = i * 64;
            unsafe {
                write.add(slot).cast::<u32>().write_unaligned(17);
                write
                    .add(slot + 4)
                    .cast::<u64>()
                    .write_unaligned(body_handle);
                write.add(slot + 12).cast::<f64>().write_unaligned(xyz[0]);
                write.add(slot + 20).cast::<f64>().write_unaligned(xyz[1]);
                write.add(slot + 28).cast::<f64>().write_unaligned(xyz[2]);
            }
        }
        assert_eq!(world_read_commands(world, 2), 2);
        let pos = mps_core::rapier::rigid_body::rigid_body_get_translation(world, body_handle);
        assert!((pos.x - 4.0).abs() < 1e-12);
        assert!((pos.y - 5.0).abs() < 1e-12);
        assert!((pos.z - 6.0).abs() < 1e-12);

        world_destroy(world);
    }

    #[test]
    fn command_ring_dispatches_add_and_remove() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_double_buffer_create(world, 512), Bool::TRUE);
        let write = world_double_buffer_write_address(world) as *mut u8;

        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let memory = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        unsafe {
            write.cast::<u32>().write_unaligned(0);
            write.add(4).cast::<u64>().write_unaligned(memory as u64);
        }
        assert_eq!(world_read_commands(world, 1), 1);
        assert_eq!(world_get_rigid_body_set_size(world), 1);

        let handle = unsafe { (*world).inner.bodies.iter().next().unwrap().0 };
        let raw = mps_core::rapier::ffi::pack_rigid_body_handle(handle);
        let write_out = world_double_buffer_write_out_address(world) as *const u8;
        assert_eq!(unsafe { write_out.cast::<u64>().read_unaligned() }, raw);
        unsafe {
            write.cast::<u32>().write_unaligned(3);
            write.add(4).cast::<u64>().write_unaligned(raw);
            write.add(12).cast::<u32>().write_unaligned(0);
        }
        assert_eq!(world_read_commands(world, 1), 1);
        assert_eq!(world_get_rigid_body_set_size(world), 0);
        assert_eq!(unsafe { write_out.cast::<u64>().read_unaligned() }, 1);

        world_destroy(world);
    }

    #[test]
    fn command_ring_adds_collider_with_pending_parent() {
        let world = world_create(Vec3::default());
        assert_eq!(world_double_buffer_create(world, 512), Bool::TRUE);
        let write = world_double_buffer_write_address(world) as *mut u8;
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32),
        );
        let collider = mps_core::rapier::collider::collider_builder_build(
            mps_core::rapier::collider::collider_builder_create(
                0,
                Vec3 {
                    x: 0.5,
                    y: 0.0,
                    z: 0.0,
                },
            ),
        );
        unsafe {
            write.cast::<u32>().write_unaligned(0);
            write.add(4).cast::<u64>().write_unaligned(body as u64);
            write.add(64).cast::<u32>().write_unaligned(2);
            write
                .add(64 + 4)
                .cast::<u64>()
                .write_unaligned(collider as u64);
            write.add(64 + 12).cast::<u64>().write_unaligned(u64::MAX);
            write.add(64 + 20).cast::<u32>().write_unaligned(0);
        }
        assert_eq!(world_read_commands(world, 2), 2);
        assert_eq!(world_get_rigid_body_set_size(world), 1);
        assert_eq!(world_get_collider_set_size(world), 1);
        world_destroy(world);
    }
}
