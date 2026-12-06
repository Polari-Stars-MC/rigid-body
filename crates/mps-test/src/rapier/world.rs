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
        assert_eq!(world_body_snapshot_count(world), 1);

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

        let mut out_handles = [0; 1];
        let mut values = [0.0; 13];
        assert_eq!(
            world_body_snapshot(
                world,
                out_handles.as_mut_ptr(),
                values.as_mut_ptr(),
                out_handles.len() as u32,
            ),
            1
        );
        assert_eq!(out_handles[0], handle);
        assert_eq!(&values[..3], &[1.0, 2.0, 3.0]);
        assert_eq!(&values[7..10], &[4.0, 5.0, 6.0]);

        world_destroy(world);
    }

    /// `world_body_snapshot_after` is the lock-free, fused-parallel variant of
    /// `world_body_snapshot`: same 13-lane payload/handle order, but it writes
    /// straight into the caller buffers. Compare both byte-for-byte, including
    /// the handle lane, the values-only path and partial capacity.
    #[test]
    fn body_snapshot_after_matches_locked_snapshot() {
        const N: usize = 130; // >= PAR_MIN_ITEMS so the fused pass runs parallel
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        // One fixed body (must be included by the "all bodies" snapshot).
        let fixed_builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Fixed as u32);
        let fixed_mem = mps_core::rapier::rigid_body::rigid_body_builder_build(fixed_builder);
        mps_core::rapier::rigid_body::world_insert_rigid_body(world, fixed_mem);

        let mut handles = Vec::with_capacity(N);
        for _ in 0..N {
            let builder =
                mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
            let mem = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
            handles.push(mps_core::rapier::rigid_body::world_insert_rigid_body(
                world, mem,
            ));
        }

        let mut poses = vec![0.0f64; N * 7];
        let mut vels = vec![0.0f64; N * 6];
        for i in 0..N {
            let p = &mut poses[i * 7..i * 7 + 7];
            p[0] = i as f64;
            p[1] = 2.0 * i as f64;
            p[2] = -(i as f64);
            p[6] = 1.0;
            let v = &mut vels[i * 6..i * 6 + 6];
            v[0] = 0.1 * i as f64;
            v[1] = 0.2;
            v[2] = -0.3;
            v[3] = 0.01;
            v[4] = 0.02;
            v[5] = 0.03;
        }
        assert_eq!(
            world_update_body_poses(
                world,
                handles.as_ptr(),
                poses.as_ptr(),
                N as u32,
                Bool::TRUE
            ),
            N as u32
        );
        assert_eq!(
            world_update_body_velocities(
                world,
                handles.as_ptr(),
                vels.as_ptr(),
                N as u32,
                Bool::TRUE
            ),
            N as u32
        );

        let total = world_body_snapshot_after_count(world) as usize;
        assert_eq!(total, N + 1);
        assert_eq!(total, world_body_snapshot_count(world) as usize);

        let mut h_after = vec![0u64; total];
        let mut v_after = vec![0.0f64; total * 13];
        assert_eq!(
            world_body_snapshot_after(
                world,
                h_after.as_mut_ptr(),
                v_after.as_mut_ptr(),
                total as u32
            ),
            total as u32
        );

        let mut h_locked = vec![0u64; total];
        let mut v_locked = vec![0.0f64; total * 13];
        assert_eq!(
            world_body_snapshot(
                world,
                h_locked.as_mut_ptr(),
                v_locked.as_mut_ptr(),
                total as u32
            ),
            total as u32
        );
        assert_eq!(h_after, h_locked, "handle lane/order must match");
        assert_eq!(v_after, v_locked, "13-lane payload must match");

        // Values-only path: the handle lane is optional.
        let mut v_only = vec![0.0f64; total * 13];
        assert_eq!(
            world_body_snapshot_after(
                world,
                std::ptr::null_mut(),
                v_only.as_mut_ptr(),
                total as u32
            ),
            total as u32
        );
        assert_eq!(v_only, v_locked);

        // Partial capacity writes only the first `capacity` bodies.
        let mut h_cap = [0u64; 2];
        let mut v_cap = [0.0f64; 2 * 13];
        assert_eq!(
            world_body_snapshot_after(world, h_cap.as_mut_ptr(), v_cap.as_mut_ptr(), 2),
            2
        );
        assert_eq!(h_cap, [h_locked[0], h_locked[1]]);
        assert_eq!(v_cap, v_locked[..2 * 13]);

        // Invalid arguments are rejected without touching the buffers.
        assert_eq!(
            world_body_snapshot_after(
                world,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                total as u32
            ),
            0
        );
        assert_eq!(
            world_body_snapshot_after(world, h_after.as_mut_ptr(), v_after.as_mut_ptr(), 0),
            0
        );
        assert_eq!(
            world_body_snapshot_after(
                std::ptr::null(),
                h_after.as_mut_ptr(),
                v_after.as_mut_ptr(),
                total as u32
            ),
            0
        );
        assert_eq!(world_body_snapshot_after_count(std::ptr::null()), 0);

        world_destroy(world);
    }

    /// `world_update_body_poses_behind` must produce exactly the same world as
    /// the serial `world_update_body_poses`: same count (duplicates counted per
    /// entry), same last-wins duplicate semantics, same NaN/stale-handle skips.
    #[test]
    fn body_pose_update_behind_matches_serial() {
        const N: usize = 130; // >= PAR_MIN_ITEMS, so the behind write is parallel

        fn snapshot(world: *mut WorldHandle) -> (Vec<u64>, Vec<f64>) {
            let total = world_body_snapshot_count(world) as usize;
            let mut handles = vec![0u64; total];
            let mut values = vec![0.0f64; total * 13];
            let n = world_body_snapshot(
                world,
                handles.as_mut_ptr(),
                values.as_mut_ptr(),
                total as u32,
            );
            assert_eq!(n as usize, total);
            (handles, values)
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

        let (ha, va) = snapshot(world_a);
        let (hb, vb) = snapshot(world_b);
        assert_eq!(ha, hb, "handle lane must match");
        assert_eq!(va, vb, "pose/velocity payload must match");
        assert_eq!(va[5 * 13], 7.0, "duplicate must be last-wins");
        assert_eq!(va[5 * 13 + 1], 8.0);
        assert_eq!(va[7 * 13], 7.0, "NaN entry must be skipped, original kept");
        assert_eq!(va[7 * 13 + 1], 107.0);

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
        let (ha, va) = snapshot(world_a);
        let (hb, vb) = snapshot(world_b);
        assert_eq!(ha, hb);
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
}
