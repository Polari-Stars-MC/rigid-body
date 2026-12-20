#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::BodyStatus;
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::world::*;

    fn u32_at(base: *const u8, offset: usize) -> u32 {
        unsafe { base.add(offset).cast::<u32>().read_unaligned() }
    }

    fn u64_at(base: *const u8, offset: usize) -> u64 {
        unsafe { base.add(offset).cast::<u64>().read_unaligned() }
    }

    fn read_data(world: *mut mps_core::rapier::ffi::WorldHandle) -> *const u8 {
        world_double_buffer_refresh_read(world) as *const u8
    }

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

    /// B1: body-level simulation domains. Domain 0 is reserved, membership moves take effect immediately, and bodies frozen in an inactive domain
    /// are not advanced by world_step (their poses stay bit-identical), resuming once active again.
    #[test]
    fn simulation_domain_freeze_and_thaw() {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_ex, world_insert_collider_with_parent,
        };
        use mps_core::rapier::ffi::convert::pack_rigid_body_handle;
        use mps_core::rapier::ffi::{ShapeDesc, ShapeType};
        use mps_core::rapier::rigid_body::{
            rigid_body_builder_build, rigid_body_builder_create,
            rigid_body_builder_set_translation, world_insert_rigid_body,
        };

        let world = world_create(Vec3 {
            x: -9.81,
            y: 0.0,
            z: 0.0,
        });
        assert_eq!(
            world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 1),
            Bool::TRUE
        );
        // Two free-falling balls (with colliders - bodies without a collider never join an island and are not integrated).
        let make_body = |y: f64| {
            let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
            rigid_body_builder_set_translation(builder, Vec3 { x: 0.0, y, z: 0.0 });
            let handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
            let shape = ShapeDesc {
                shape_type: ShapeType::Ball as u32,
                a: 0.5,
                ..Default::default()
            };
            let collider = collider_builder_build(collider_builder_create_ex(shape));
            world_insert_collider_with_parent(world, collider, handle);
            handle
        };
        let a = make_body(10.0);
        let b = make_body(20.0);
        assert_ne!(a, 0);
        assert_ne!(b, 0);

        // Domain 2 stays enabled, providing a non-zero thaw destination.
        assert_eq!(rigid_body_set_simulation_domain(world, b, 2), Bool::TRUE);

        // Domain 1: contains only a.
        assert_eq!(rigid_body_set_simulation_domain(world, a, 1), Bool::TRUE);
        assert_eq!(world_domain_body_count(world, 1), 1);
        // Domain 0 is reserved; an unknown domain returns -1 and sets ERR_NOT_FOUND(3).
        assert_eq!(world_domain_body_count(world, 0), -1);
        assert_eq!(mps_core::rapier::error::last_error_code(), 3);

        // Deactivate domain 1: a freezes.
        assert_eq!(world_set_domain_active(world, 1, Bool::FALSE), 1);
        // Reserving domain 0 is an error: invalid.
        assert_eq!(world_set_domain_active(world, 0, Bool::FALSE), 0);
        assert_eq!(mps_core::rapier::error::last_error_code(), 2);

        // Step 60 times: b falls (v ≈ -9.81 m/s after 1 s ≈ -9.81), a's pose stays bit-identical.
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }
        let snapshot = |handle: u64| -> Vec<u64> {
            let w = unsafe { &(*world).inner };
            let body = mps_core::rapier::ffi::convert::unpack_rigid_body_handle(handle);
            let b = w.bodies.get(body).unwrap();
            let t = b.translation();
            let v = b.linvel();
            vec![
                t.x.to_bits(),
                t.y.to_bits(),
                t.z.to_bits(),
                v.x.to_bits(),
                v.y.to_bits(),
                v.z.to_bits(),
            ]
        };
        let a_frozen = snapshot(a);
        let b_fallen = snapshot(b);
        // Gravity along -x: active bodies have v.x ≠ 0 and their x pose has left 0.
        assert!(
            b_fallen[3] != 0 && b_fallen[0] != 0,
            "active body must have fallen: {b_fallen:?}"
        );
        // Step again after restoring: a starts falling.
        assert_eq!(world_set_domain_active(world, 1, Bool::TRUE), 1);
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }
        let a_thawed = snapshot(a);
        assert!(
            a_thawed[3] != 0 && a_thawed[3] != a_frozen[3] && a_thawed[0] != a_frozen[0],
            "thawed body must start falling: {a_thawed:?} vs frozen {a_frozen:?}"
        );
        // Poses are preserved bit-exactly while frozen (checked at the restore instant: the pose before the first step after
        // thaw is not reset by a checkpoint - verifying the relation between the frozen-period snapshot and the expectation
        // before the first step after restore is too convoluted, so instead two consecutive frozen-period snapshots must match).
        assert_eq!(world_set_domain_active(world, 1, Bool::FALSE), 1);
        let a_before = snapshot(a);
        for _ in 0..10 {
            world_step(world, 1.0 / 60.0);
        }
        let a_after = snapshot(a);
        assert_eq!(
            a_before, a_after,
            "frozen body pose must be bit-identical across steps"
        );

        // Moving directly from inactive domain 1 to enabled domain 2 must thaw
        // the body; requiring a detour through domain 0 loses simulation time.
        let a_enabled = || {
            let w = unsafe { &(*world).inner };
            w.bodies
                .get(mps_core::rapier::ffi::convert::unpack_rigid_body_handle(a))
                .unwrap()
                .is_enabled()
        };
        assert!(!a_enabled());
        assert_eq!(rigid_body_set_simulation_domain(world, a, 2), Bool::TRUE);
        assert!(a_enabled());
        assert_eq!(world_domain_body_count(world, 1), 0);
        assert_eq!(world_domain_body_count(world, 2), 2);
        for _ in 0..10 {
            world_step(world, 1.0 / 60.0);
        }
        assert_ne!(snapshot(a), a_after);

        // Move back to domain 0: the membership table clears and the body becomes active again.
        assert_eq!(rigid_body_set_simulation_domain(world, a, 0), Bool::TRUE);
        assert_eq!(world_domain_body_count(world, 1), 0);
        for _ in 0..10 {
            world_step(world, 1.0 / 60.0);
        }
        let a_free = snapshot(a);
        assert_ne!(
            a_free, a_after,
            "body returned to domain 0 must resume falling"
        );
        assert!(
            a_free[3] != 0,
            "resumed body must gain velocity: {a_free:?}"
        );

        world_destroy(world);
        let _ = pack_rigid_body_handle; // import keepalive (handle packing is already used via world_insert_rigid_body)
    }

    /// B1 performance evidence: a 2000-body world with 90% frozen in an inactive domain, comparing step time against
    /// the all-active baseline. The data source for docs/evidence/performance-domains-fracture.md §1
    /// (the promise: frozen overhead < 40% of the all-active baseline).
    #[test]
    #[ignore = "performance evidence; run with --ignored --release"]
    fn domain_freeze_step_cost_ratio() {
        use mps_core::rapier::collider::{
            collider_builder_build, collider_builder_create_ex, world_insert_collider_with_parent,
        };
        use mps_core::rapier::ffi::{ShapeDesc, ShapeType};
        use mps_core::rapier::rigid_body::{
            rigid_body_builder_build, rigid_body_builder_create,
            rigid_body_builder_set_translation, world_insert_rigid_body,
        };
        use std::time::Instant;

        const N: usize = 2000;
        const FROZEN: usize = 1800;

        let build = || -> (*mut WorldHandle, Vec<u64>) {
            let world = world_create(Vec3 {
                x: -9.81,
                y: 0.0,
                z: 0.0,
            });
            assert_eq!(
                world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 1),
                Bool::TRUE
            );
            let shape = ShapeDesc {
                shape_type: ShapeType::Ball as u32,
                a: 0.5,
                ..Default::default()
            };
            let mut handles = Vec::with_capacity(N);
            for i in 0..N {
                let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
                rigid_body_builder_set_translation(
                    builder,
                    Vec3 {
                        x: (i % 40) as f64 * 1.2,
                        y: (i / 40) as f64 * 1.2 + 1.0,
                        z: 0.0,
                    },
                );
                let handle = world_insert_rigid_body(world, rigid_body_builder_build(builder));
                let collider = collider_builder_build(collider_builder_create_ex(shape));
                world_insert_collider_with_parent(world, collider, handle);
                handles.push(handle);
            }
            (world, handles)
        };

        // Baseline: 60 steps, all active.
        let (world_a, _) = build();
        let t0 = Instant::now();
        for _ in 0..60 {
            world_step(world_a, 1.0 / 60.0);
        }
        let base = t0.elapsed().as_secs_f64();
        world_destroy(world_a);

        // Frozen domain: 1800 bodies moved into domain 1 → deactivated → 60 steps.
        let (world_b, handles) = build();
        for h in &handles[..FROZEN] {
            assert_eq!(rigid_body_set_simulation_domain(world_b, *h, 1), Bool::TRUE);
        }
        assert_eq!(
            world_set_domain_active(world_b, 1, Bool::FALSE),
            FROZEN as u32
        );
        let t1 = Instant::now();
        for _ in 0..60 {
            world_step(world_b, 1.0 / 60.0);
        }
        let frozen = t1.elapsed().as_secs_f64();
        world_destroy(world_b);

        let ratio = frozen / base;
        println!(
            "base(2000 active) = {base:.4}s, frozen(200 active + 1800 frozen) = {frozen:.4}s, ratio = {ratio:.3}"
        );
        // The earlier promise: merely having a frozen domain must not make stepping more than 40% slower than
        // the all-active baseline (the real gain comes from reduced broad-phase/island work; here the frozen bodies contribute
        // almost no work, so the ratio is dominated by the 200 active bodies and is expected to be well below 0.4).
        assert!(
            ratio < 0.4,
            "frozen-domain step ratio {ratio:.3} exceeds 0.4"
        );
    }

    // ------------------------------------------------------------------
    // Floating-origin recentering (§2)
    // ------------------------------------------------------------------

    /// Build a minimal zero-gravity world holding a single dynamic rigid body; returns `(world, handle)`.
    fn world_with_one_body(
        gravity: Vec3,
        at: Vec3,
    ) -> (*mut mps_core::rapier::ffi::WorldHandle, u64) {
        let world = world_create(gravity);
        assert!(!world.is_null());
        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        let handles = [handle];
        let poses = [at.x, at.y, at.z, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(
            world_update_body_poses(world, handles.as_ptr(), poses.as_ptr(), 1, Bool::TRUE),
            1
        );
        (world, handle)
    }

    #[test]
    fn auto_recenter_moves_the_world_to_the_pivot_and_reports_the_offset() {
        let (world, handle) = world_with_one_body(
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
            Vec3 {
                x: 1000.0,
                y: 2000.0,
                z: 3000.0,
            },
        );

        let mut offset = Vec3::default();
        let executed = unsafe { world_auto_recenter(world, handle, 1.0, &mut offset) };
        assert_eq!(
            executed, 1,
            "a pivot far past the threshold must trigger a recenter"
        );
        assert_eq!(offset.x, -1000.0);
        assert_eq!(offset.y, -2000.0);
        assert_eq!(offset.z, -3000.0);

        let after = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!(after.x, 0.0, "body must land exactly on the new origin");
        assert_eq!(after.y, 0.0);
        assert_eq!(after.z, 0.0);
        world_destroy(world);
    }

    #[test]
    fn auto_recenter_is_a_noop_when_the_pivot_is_within_the_threshold() {
        let (world, handle) = world_with_one_body(
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
            Vec3 {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
        );
        let mut offset = Vec3 {
            x: 7.0,
            y: 7.0,
            z: 7.0,
        };
        let executed = unsafe { world_auto_recenter(world, handle, 1.0, &mut offset) };
        assert_eq!(executed, 0, "within the threshold the world must not move");
        assert_eq!(
            offset.x, 7.0,
            "out_offset must be left untouched on a no-op"
        );
        let after = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!(after.x, 0.5, "position must be unchanged");
        world_destroy(world);
    }

    #[test]
    fn auto_recenter_rejects_bad_thresholds_and_dead_handles() {
        use mps_core::rapier::error::{ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, last_error_code};

        let (world, handle) = world_with_one_body(
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
            Vec3 {
                x: 1000.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let mut offset = Vec3::default();

        for bad in [0.0_f64, -1.0, f64::NAN, f64::INFINITY] {
            let executed = unsafe { world_auto_recenter(world, handle, bad, &mut offset) };
            assert_eq!(executed, 0, "threshold {bad} must be rejected");
            assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        }

        let executed = unsafe { world_auto_recenter(world, u64::MAX, 1.0, &mut offset) };
        assert_eq!(executed, 0, "a dead pivot handle must be rejected");
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // The world must still be usable after all the rejections.
        let after = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!(after.x, 1000.0);
        world_destroy(world);
    }

    /// The real payoff of the floating origin: at `1e15`, one `1/60 s`, `1 m/s` step
    /// (a displacement of 0.0167 m) is **smaller than the ulp at that magnitude (0.125 m)**, so the body does not move at all.
    /// After recentering, the same step accumulates normally.
    ///
    /// This also draws the boundary: recentering makes motion **after** the call representable; it cannot recover
    /// bits that already collapsed during storage (§2C).
    #[test]
    fn auto_recenter_makes_sub_ulp_motion_representable_again() {
        let (world, handle) = world_with_one_body(
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 1.0e15,
                y: 0.0,
                z: 0.0,
            },
        );
        let handles = [handle];
        let velocities = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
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

        let far = 1.0e15_f64;
        let dt = 1.0 / 60.0;
        // Sleeping would zero the velocity once the body stops displacing — and
        // at 1e15 it stops displacing precisely because the step is sub-ulp.
        // That would confound the thing under test (representability), so turn
        // sleeping off for this case.
        assert_eq!(
            world_apply_runtime_settings(world, 4, 1, 0, 0, 0, 0),
            Bool::TRUE
        );
        let v_set = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        assert_eq!(v_set.x, 1.0, "velocity write must take effect");
        for _ in 0..60 {
            world_step(world, dt);
        }
        let stuck = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!(
            stuck.x, far,
            "at 1e15 a 0.0167 m step is below the ulp, so the body cannot move at all"
        );

        // Re-anchor onto the body, then the same steps accumulate correctly.
        let mut offset = Vec3::default();
        let executed = unsafe { world_auto_recenter(world, handle, 1.0, &mut offset) };
        assert_eq!(executed, 1);
        let anchored = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert_eq!(
            anchored.x, 0.0,
            "recenter must put the body at the new origin"
        );

        for _ in 0..60 {
            world_step(world, dt);
        }
        let moved = mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle);
        assert!(
            (moved.x - 1.0).abs() < 1.0e-6,
            "after recentering the same 60 steps must advance by ~1 m, got {}",
            moved.x
        );
        world_destroy(world);
    }
    #[test]
    fn double_destroy_is_rejected_instead_of_freeing_twice() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        mps_core::rapier::error::last_error_clear();
        world_destroy(world);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_OK
        );

        // A second destroy on the same pointer must be rejected: the magic word
        // is claimed atomically, so the allocation cannot be freed twice.
        world_destroy(world);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn entry_points_reject_a_destroyed_handle() {
        let world = world_create(Vec3::default());
        let alive = world_get_gravity(world);
        assert_eq!(alive.y, 0.0);
        world_destroy(world);
        mps_core::rapier::error::last_error_clear();

        // The stale handle must be rejected by the magic check rather than
        // dereferenced as a live world.
        let stale = world_get_gravity(world);
        assert_eq!(stale.x, 0.0);
        assert_ne!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_OK,
            "a destroyed handle must report an error, not silently succeed"
        );
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn forged_world_pointer_is_rejected_without_being_read() {
        // An aligned address that never came from `world_create`. Reading
        // through it would fault, so a pass proves validation does not
        // dereference the pointer.
        let forged = std::ptr::dangling_mut::<WorldHandle>();
        assert!(!unsafe { WorldHandle::is_valid(forged) });

        mps_core::rapier::error::last_error_clear();
        let gravity = world_get_gravity(forged);
        assert_eq!(gravity.x, 0.0);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );

        world_destroy(forged);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn destroyed_world_address_is_never_reused() {
        // `world_destroy` keeps the handle shell, so no later world can be
        // allocated at a destroyed world's address and a stale pointer can
        // never come to name a live world.
        let destroyed: Vec<usize> = (0..64)
            .map(|_| {
                let world = world_create(Vec3::default());
                world_destroy(world);
                world as usize
            })
            .collect();
        let live: Vec<*mut WorldHandle> = (0..64).map(|_| world_create(Vec3::default())).collect();
        for world in &live {
            assert!(
                !destroyed.contains(&(*world as usize)),
                "a new world reused a destroyed world's address"
            );
        }
        for addr in &destroyed {
            assert!(!unsafe { WorldHandle::is_valid(*addr as *const WorldHandle) });
        }
        for world in live {
            world_destroy(world);
        }
        // The shell is `magic` + the inline gate + the mirror and ingress
        // headers + the boxed state pointer. It is pinned here so a future field
        // cannot silently grow the per-world allocation. The ingress header is
        // one published word (buffer, slot count and enable bit together), which
        // is what a resize has to keep indivisible. The mirror header holds two
        // buffer pointers since the render-interpolation previous-tick buffer
        // was added, which is the 144 -> 152 growth pinned here.
        assert_eq!(std::mem::size_of::<WorldHandle>(), 152);
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn is_valid_tracks_the_world_lifetime() {
        let world = world_create(Vec3::default());
        assert!(unsafe { WorldHandle::is_valid(world) });
        world_destroy(world);
        assert!(!unsafe { WorldHandle::is_valid(world) });
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn concurrent_calls_and_destroy_never_touch_a_freed_world() {
        // Readers hammer one world while the main thread destroys it. Every
        // reader call must either see the live world or be rejected; none may
        // read the freed allocation (checked by the ASAN lane).
        for _ in 0..20 {
            let world = world_create(Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            });
            let addr = world as usize;
            let start = std::sync::Arc::new(std::sync::Barrier::new(5));
            let readers: Vec<_> = (0..4)
                .map(|_| {
                    let start = std::sync::Arc::clone(&start);
                    std::thread::spawn(move || {
                        start.wait();
                        let world = addr as *mut WorldHandle;
                        for _ in 0..200 {
                            let g = world_get_gravity(world);
                            assert!(g.y == -9.81 || g.y == 0.0, "unexpected gravity {}", g.y);
                        }
                        mps_core::rapier::error::last_error_clear();
                    })
                })
                .collect();
            start.wait();
            world_destroy(world);
            assert_eq!(
                mps_core::rapier::error::last_error_code(),
                mps_core::rapier::error::ERR_OK
            );
            for reader in readers {
                reader.join().expect("reader thread panicked");
            }
            assert!(!unsafe { WorldHandle::is_valid(world) });
        }
        mps_core::rapier::error::last_error_clear();
    }

    #[test]
    fn non_finite_gravity_is_rejected_with_an_error() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        mps_core::rapier::error::last_error_clear();
        world_set_gravity(
            world,
            Vec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_INVALID_ARGUMENT
        );
        // The rejected value must not have been applied.
        let gravity = world_get_gravity(world);
        assert_eq!(gravity.y, -9.81);

        // `world_create` must reject it the same way instead of silently
        // substituting zero gravity (a world that looks valid but never falls).
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            mps_core::rapier::error::last_error_clear();
            let rejected = world_create(Vec3 {
                x: bad,
                y: 0.0,
                z: 0.0,
            });
            assert!(rejected.is_null(), "gravity {bad} must be rejected");
            assert_eq!(
                mps_core::rapier::error::last_error_code(),
                mps_core::rapier::error::ERR_INVALID_ARGUMENT
            );
        }

        world_destroy(world);
    }

    #[test]
    fn oversized_terrain_material_table_is_rejected() {
        // Header layout: `+0 i32 material_count`, `+4 i32 palette_len`.
        let mut header = [0u8; 8];
        header[0..4].copy_from_slice(&i32::MAX.to_le_bytes());
        header[4..8].copy_from_slice(&0i32.to_le_bytes());
        mps_core::rapier::error::last_error_clear();
        // The counts are host-supplied and must be capped before the first read.
        let accepted = unsafe { mps_core::rapier::minecraft::set_global_tables(header.as_ptr()) };
        assert!(!accepted);
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_CAPACITY
        );
        mps_core::rapier::error::last_error_clear();
    }

    // ------------------------------------------------------------------
    // End-of-step user force/torque clear policy
    // ------------------------------------------------------------------

    /// Build a gravity-free world holding one dynamic body with a `0.5`
    /// half-extent cuboid collider. Density defaults to 1, so the body has mass
    /// 1 and a non-zero angular inertia - both are needed to observe a force and
    /// a torque, and a collider-less body has zero inertia.
    fn world_with_one_box() -> (*mut mps_core::rapier::ffi::WorldHandle, u64) {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        let collider_builder = mps_core::rapier::collider::collider_builder_create_ex(ShapeDesc {
            shape_type: 1, // Cuboid
            a: 0.5,
            b: 0.5,
            c: 0.5,
            d: 0.0,
        });
        let collider = mps_core::rapier::collider::collider_builder_build(collider_builder);
        mps_core::rapier::collider::world_insert_collider_with_parent(world, collider, handle);
        (world, handle)
    }

    #[test]
    fn after_step_force_torque_clear_flags() {
        let dt = 1.0 / 60.0;
        let force = Vec3 {
            x: 6.0,
            y: 0.0,
            z: 0.0,
        };
        let torque = Vec3 {
            x: 0.0,
            y: 5.0,
            z: 0.0,
        };

        // --- Defaults: force is cleared after the step, torque is not. ---
        let (world, handle) = world_with_one_box();
        assert_eq!(
            world_get_clear_user_force_after_step(world),
            Bool::TRUE,
            "the default must reproduce the historical one-shot force"
        );
        assert_eq!(
            world_get_clear_user_torque_after_step(world),
            Bool::FALSE,
            "the default must reproduce the historical persistent torque"
        );

        // A force applied once moves the body for exactly one step.
        assert_eq!(
            mps_core::rapier::rigid_body::rigid_body_add_force(world, handle, force, Bool::TRUE),
            Bool::TRUE
        );
        world_step(world, dt);
        let mass = mps_core::rapier::rigid_body::rigid_body_get_mass(world, handle);
        assert!(mass > 0.0, "the test body must have a positive mass");
        let v1 = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        let expected = force.x * dt / mass;
        assert!(
            (v1.x - expected).abs() < 1e-9,
            "one step of force must give force * dt / mass = {expected}, got {}",
            v1.x
        );
        world_step(world, dt);
        let v2 = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        assert!(
            (v2.x - v1.x).abs() < 1e-12,
            "with the default flag the force must be spent after one step: {} -> {}",
            v1.x,
            v2.x
        );

        // A torque applied once keeps acting across two steps.
        assert_eq!(
            mps_core::rapier::rigid_body::rigid_body_add_torque(world, handle, torque, Bool::TRUE),
            Bool::TRUE
        );
        world_step(world, dt);
        let w1 = mps_core::rapier::rigid_body::rigid_body_get_angvel(world, handle);
        assert!(
            w1.y > 0.0,
            "the applied torque must spin the body up, got y={}",
            w1.y
        );
        world_step(world, dt);
        let w2 = mps_core::rapier::rigid_body::rigid_body_get_angvel(world, handle);
        assert!(
            (w2.y - 2.0 * w1.y).abs() < 1e-9,
            "with the default flag the torque must keep acting: {} -> {}",
            w1.y,
            w2.y
        );
        world_destroy(world);

        // --- Flipped: force persists, torque becomes one-shot. ---
        let (world, handle) = world_with_one_box();
        assert_eq!(
            world_set_clear_user_force_after_step(world, Bool::FALSE),
            Bool::TRUE
        );
        assert_eq!(world_get_clear_user_force_after_step(world), Bool::FALSE);
        assert_eq!(
            world_set_clear_user_torque_after_step(world, Bool::TRUE),
            Bool::TRUE
        );
        assert_eq!(world_get_clear_user_torque_after_step(world), Bool::TRUE);

        assert_eq!(
            mps_core::rapier::rigid_body::rigid_body_add_force(world, handle, force, Bool::TRUE),
            Bool::TRUE
        );
        world_step(world, dt);
        let v1 = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        world_step(world, dt);
        let v2 = mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle);
        assert!(
            (v2.x - 2.0 * v1.x).abs() < 1e-9,
            "with the flag off the force must persist: {} -> {}",
            v1.x,
            v2.x
        );

        assert_eq!(
            mps_core::rapier::rigid_body::rigid_body_add_torque(world, handle, torque, Bool::TRUE),
            Bool::TRUE
        );
        world_step(world, dt);
        let w1 = mps_core::rapier::rigid_body::rigid_body_get_angvel(world, handle);
        assert!(w1.y > 0.0);
        world_step(world, dt);
        let w2 = mps_core::rapier::rigid_body::rigid_body_get_angvel(world, handle);
        assert!(
            (w2.y - w1.y).abs() < 1e-12,
            "with the flag on the torque must be spent after one step: {} -> {}",
            w1.y,
            w2.y
        );
        world_destroy(world);
    }

    #[test]
    fn clear_flag_entries_reject_a_null_world() {
        assert_eq!(
            world_set_clear_user_force_after_step(std::ptr::null_mut(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        assert_eq!(
            world_get_clear_user_force_after_step(std::ptr::null()),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        assert_eq!(
            world_set_clear_user_torque_after_step(std::ptr::null_mut(), Bool::TRUE),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        assert_eq!(
            world_get_clear_user_torque_after_step(std::ptr::null()),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
    }

    /// A falling dynamic box (the s217 fixed-step reference scene): one cuboid
    /// body, so every frame is a reproducible integration.
    fn falling_world() -> (*mut mps_core::rapier::ffi::WorldHandle, u64) {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());
        let builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Dynamic as u32);
        let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
        let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        let collider_builder = mps_core::rapier::collider::collider_builder_create_ex(ShapeDesc {
            shape_type: 1, // Cuboid
            a: 0.5,
            b: 0.5,
            c: 0.5,
            d: 0.0,
        });
        let collider = mps_core::rapier::collider::collider_builder_build(collider_builder);
        mps_core::rapier::collider::world_insert_collider_with_parent(world, collider, handle);
        (world, handle)
    }

    /// Translation and linear velocity of one body, for comparison.
    fn pose(world: *mut mps_core::rapier::ffi::WorldHandle, handle: u64) -> (Vec3, Vec3) {
        (
            mps_core::rapier::rigid_body::rigid_body_get_translation(world, handle),
            mps_core::rapier::rigid_body::rigid_body_get_linvel(world, handle),
        )
    }

    /// The pose fields of one body as raw bits, so "identical" means
    /// bit-identical and not merely close.
    fn pose_bits(world: *mut mps_core::rapier::ffi::WorldHandle, handle: u64) -> [u64; 6] {
        let (t, v) = pose(world, handle);
        [
            t.x.to_bits(),
            t.y.to_bits(),
            t.z.to_bits(),
            v.x.to_bits(),
            v.y.to_bits(),
            v.z.to_bits(),
        ]
    }

    /// s217: with `fixed_dt = 0.016`, two `world_step(0.016)` calls and one
    /// `world_step(0.032)` call run the very same sequence of frames, so the
    /// final poses agree bit for bit — and the single double frame is not the
    /// intermediate pose of the two-call run (it really ran two frames).
    #[test]
    fn fixed_step_two_half_frames_match_one_double_frame() {
        let fixed = 0.016f64;

        let (world_halves, handle_halves) = falling_world();
        assert_eq!(world_set_fixed_step(world_halves, fixed), Bool::TRUE);
        world_step(world_halves, fixed);
        let after_first = pose_bits(world_halves, handle_halves);
        world_step(world_halves, fixed);
        let after_second = pose_bits(world_halves, handle_halves);
        assert_eq!(
            world_get_dropped_fixed_steps(world_halves),
            0,
            "an exact multiple of the fixed dt must not drop anything"
        );

        let (world_double, handle_double) = falling_world();
        assert_eq!(world_set_fixed_step(world_double, fixed), Bool::TRUE);
        world_step(world_double, 2.0 * fixed);
        assert_eq!(world_get_dropped_fixed_steps(world_double), 0);

        assert_eq!(
            after_second,
            pose_bits(world_double, handle_double),
            "two half frames and one double frame must land on the same pose"
        );
        assert_ne!(
            after_first, after_second,
            "the intermediate pose must differ from the final one, or the test proves nothing"
        );

        world_destroy(world_halves);
        world_destroy(world_double);
    }

    #[test]
    fn fixed_step_decimal_multiple_matches_three_frames() {
        let (reference, body) = falling_world();
        let (combined, other) = falling_world();
        for world in [reference, combined] {
            assert_eq!(world_set_fixed_step(world, 0.1), Bool::TRUE);
            assert_eq!(world_set_max_substeps(world, 3), Bool::TRUE);
        }
        for _ in 0..3 {
            world_step(reference, 0.1);
        }
        world_step(combined, 0.3);
        let expected = pose_bits(reference, body);
        assert_eq!(pose_bits(combined, other), expected);
        assert_eq!(world_get_dropped_fixed_steps(combined), 0);
        world_step(combined, 0.1 - 1e-12);
        assert_eq!(pose_bits(combined, other), expected);
        world_step(combined, 2e-12);
        world_step(reference, 0.1);
        assert_eq!(pose_bits(combined, other), pose_bits(reference, body));
        world_destroy(reference);
        world_destroy(combined);
    }

    /// s217: time beyond the `max_substeps` clamp is dropped for real and
    /// counted exactly once. The accumulator keeps only the fraction of a
    /// substep, so a later frame cannot replay the refused time and count it
    /// again, and a drop is not an error (the error slot stays clear, because
    /// `world_step` returns `()`).
    #[test]
    fn fixed_step_overflow_is_dropped_and_counted() {
        let fixed = 0.016f64;
        let (world, _handle) = falling_world();
        assert_eq!(world_set_fixed_step(world, fixed), Bool::TRUE);
        assert_eq!(world_set_max_substeps(world, 1), Bool::TRUE);
        assert_eq!(world_get_dropped_fixed_steps(world), 0);

        // 0.1 s of host time covers 6 whole substeps; the clamp keeps one and
        // drops the other five.
        world_step(world, 0.1);
        assert_eq!(world_get_dropped_fixed_steps(world), 5);

        // The dropped time is gone. This frame only delivers its own 0.016 s
        // plus the sub-substep remainder (0.004 s): one substep, no new drop.
        // The old behaviour banked the 0.084 s of refused time here and counted
        // five more drops, i.e. it counted the same time again.
        world_step(world, fixed);
        assert_eq!(world_get_dropped_fixed_steps(world), 5);

        // Jitter around the fixed rate does not inflate the counter either:
        // the accumulator always holds less than one substep, so a frame that
        // is not clamped never drops anything.
        for dt in [fixed * 0.5, fixed, fixed * 0.75, fixed * 0.9, fixed * 0.6] {
            world_step(world, dt);
        }
        assert_eq!(
            world_get_dropped_fixed_steps(world),
            5,
            "only the clamped frame may drop substeps; later frames must not repeat the count"
        );

        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            0,
            "a dropped frame is not an error: world_step must not set the error slot"
        );

        world_destroy(world);
    }

    /// s217: a clamped frame leaves no catch-up backlog behind. The frames
    /// after the hitch must advance exactly the span that was simulated, so the
    /// trailing frames may not run extra substeps to "pay back" the drop.
    #[test]
    fn fixed_step_clamp_leaves_no_backlog() {
        let fixed = 0.016f64;

        // Reference: the two substeps the clamped frame runs, then ten single
        // substeps — the same simulated span a clean run of the hitch plus ten
        // frames covers.
        let (reference, reference_handle) = falling_world();
        assert_eq!(world_set_fixed_step(reference, fixed), Bool::TRUE);
        assert_eq!(world_set_max_substeps(reference, 2), Bool::TRUE);
        world_step(reference, 2.0 * fixed);
        assert_eq!(world_get_dropped_fixed_steps(reference), 0);
        for _ in 0..10 {
            world_step(reference, fixed);
        }

        let (hitch, hitch_handle) = falling_world();
        assert_eq!(world_set_fixed_step(hitch, fixed), Bool::TRUE);
        assert_eq!(world_set_max_substeps(hitch, 2), Bool::TRUE);
        // 0.1 s of host time = 6.25 substeps: two run, four are dropped and the
        // 0.004 s that fill no whole substep stays banked.
        world_step(hitch, 0.1);
        assert_eq!(world_get_dropped_fixed_steps(hitch), 4);
        for _ in 0..10 {
            world_step(hitch, fixed);
        }
        assert_eq!(
            world_get_dropped_fixed_steps(hitch),
            4,
            "the dropped substeps must not be counted again by later frames"
        );

        assert_eq!(
            pose_bits(hitch, hitch_handle),
            pose_bits(reference, reference_handle),
            "the world after a clamped frame must advance only the simulated span: \
             a backlog would run extra substeps and land elsewhere"
        );

        world_destroy(reference);
        world_destroy(hitch);
    }

    /// s217: with fixed stepping off (the default) `world_step` keeps the
    /// published variable-step behaviour bit for bit — including that asking
    /// for the same rate through the fixed entry runs the same frames, and
    /// that switching back off restores the variable path exactly.
    #[test]
    fn fixed_step_disabled_reproduces_variable_stepping() {
        let fixed = 1.0 / 60.0;

        let (world_default, handle_default) = falling_world();
        assert_eq!(
            world_get_fixed_step(world_default),
            0.0,
            "fixed stepping must be off by default"
        );
        assert_eq!(world_get_max_substeps(world_default), 8);

        let (world_fixed, handle_fixed) = falling_world();
        assert_eq!(world_set_fixed_step(world_fixed, fixed), Bool::TRUE);
        for _ in 0..3 {
            world_step(world_default, fixed);
            world_step(world_fixed, fixed);
        }
        assert_eq!(
            pose_bits(world_default, handle_default),
            pose_bits(world_fixed, handle_fixed),
            "an exact-multiple fixed frame must equal the variable frame"
        );

        // The variable path still treats one call as one frame of the host dt:
        // a double-length frame is not two calls of half the dt.
        let (world_double, handle_double) = falling_world();
        world_step(world_double, 2.0 * fixed);
        assert_ne!(
            pose_bits(world_double, handle_double),
            pose_bits(world_default, handle_default)
        );

        // Switching fixed stepping off restores that same variable path.
        let (world_off, handle_off) = falling_world();
        assert_eq!(world_set_fixed_step(world_off, 0.0), Bool::TRUE);
        assert_eq!(world_get_fixed_step(world_off), 0.0);
        world_step(world_off, 2.0 * fixed);
        assert_eq!(
            pose_bits(world_off, handle_off),
            pose_bits(world_double, handle_double)
        );

        world_destroy(world_default);
        world_destroy(world_fixed);
        world_destroy(world_double);
        world_destroy(world_off);
    }

    /// The additive `world_set_fixed_step` / `world_set_max_substeps` family:
    /// valid requests round-trip, out-of-range ones are refused with
    /// `ERR_INVALID_ARGUMENT` without changing the stored value, and a null
    /// world reports `ERR_NULL_POINTER`.
    #[test]
    fn fixed_step_settings_validate_and_round_trip() {
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_get_fixed_step(world), 0.0);
        assert_eq!(world_get_max_substeps(world), 8);
        assert_eq!(world_get_dropped_fixed_steps(world), 0);

        assert_eq!(world_set_fixed_step(world, 1.0 / 120.0), Bool::TRUE);
        assert_eq!(world_get_fixed_step(world), 1.0 / 120.0);
        assert_eq!(world_set_max_substeps(world, 1), Bool::TRUE);
        assert_eq!(world_get_max_substeps(world), 1);
        assert_eq!(world_set_max_substeps(world, 1024), Bool::TRUE);
        assert_eq!(world_get_max_substeps(world), 1024);
        assert_eq!(
            world_set_fixed_step(world, 0.0),
            Bool::TRUE,
            "0.0 is the documented off switch, not an error"
        );
        assert_eq!(world_get_fixed_step(world), 0.0);

        for bad_dt in [f64::NAN, f64::INFINITY, -1.0 / 60.0, 2.0] {
            assert_eq!(world_set_fixed_step(world, bad_dt), Bool::FALSE);
            assert_eq!(
                mps_core::rapier::error::last_error_code(),
                mps_core::rapier::error::ERR_INVALID_ARGUMENT
            );
            assert_eq!(world_get_fixed_step(world), 0.0);
        }
        for bad_steps in [0u32, 1025] {
            assert_eq!(world_set_max_substeps(world, bad_steps), Bool::FALSE);
            assert_eq!(
                mps_core::rapier::error::last_error_code(),
                mps_core::rapier::error::ERR_INVALID_ARGUMENT
            );
            assert_eq!(world_get_max_substeps(world), 1024);
        }

        assert_eq!(
            world_set_fixed_step(std::ptr::null_mut(), 1.0 / 60.0),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            mps_core::rapier::error::ERR_NULL_POINTER
        );
        assert_eq!(world_get_fixed_step(std::ptr::null()), 0.0);
        assert_eq!(world_set_max_substeps(std::ptr::null_mut(), 4), Bool::FALSE);
        assert_eq!(world_get_max_substeps(std::ptr::null()), 0);
        assert_eq!(world_get_dropped_fixed_steps(std::ptr::null()), 0);

        world_destroy(world);
    }

    /// s218: a large world stepped with regions configured and the clear-user
    /// switches flipped must produce bit-identical trajectories to a plain
    /// world, and both must match the closed-form semi-implicit free fall with
    /// a per-frame one-shot force. The per-step scratch reuse (region
    /// membership table, due list, journal-gated force clearing, index sweep
    /// that skips the increment the sync consumed) changes no result.
    #[test]
    fn per_step_scratch_reuse_keeps_large_world_results_identical() {
        const N: usize = 256;
        const STEPS: usize = 30;
        let dt = 1.0 / 60.0;
        let g = -9.81f64;
        let force = Vec3 {
            x: 2.0,
            y: 0.0,
            z: 0.0,
        };

        /// A 16x16 grid of falling cuboids, 4 m apart (never touching) and at
        /// three heights, plus the handles in insertion order.
        fn grid_world(with_region: bool) -> (*mut mps_core::rapier::ffi::WorldHandle, Vec<u64>) {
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
                let body = mps_core::rapier::rigid_body::rigid_body_builder_build(builder);
                let handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, body);
                assert_ne!(handle, 0);
                let collider_builder =
                    mps_core::rapier::collider::collider_builder_create_ex(ShapeDesc {
                        shape_type: 1, // Cuboid
                        a: 0.5,
                        b: 0.5,
                        c: 0.5,
                        d: 0.0,
                    });
                let collider = mps_core::rapier::collider::collider_builder_build(collider_builder);
                mps_core::rapier::collider::world_insert_collider_with_parent(
                    world, collider, handle,
                );
                handles.push(handle);
            }
            // One batch pose write spreads the grid.
            let mut poses = Vec::with_capacity(N * 7);
            for i in 0..N {
                let x = (i % 16) as f64 * 4.0;
                let z = (i / 16) as f64 * 4.0;
                let y = 100.0 + (i % 3) as f64;
                poses.extend_from_slice(&[x, y, z, 0.0, 0.0, 0.0, 1.0]);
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
            if with_region {
                // A wide awake region around the whole grid: the region query
                // runs every step (building and maintaining the body spatial
                // index), and every member is journaled by the wake/sleep pass.
                let changed = world_set_region_active(
                    world,
                    Vec3 {
                        x: 30.0,
                        y: 100.0,
                        z: 30.0,
                    },
                    60.0,
                    Bool::TRUE,
                );
                assert_eq!(changed, 0, "awake bodies are not re-woken");
                // Flip both clear switches: the journal-gated clearing then
                // runs with a non-empty journal, and the force path is live.
                assert_eq!(
                    world_set_clear_user_force_after_step(world, Bool::FALSE),
                    Bool::TRUE
                );
                assert_eq!(
                    world_set_clear_user_torque_after_step(world, Bool::TRUE),
                    Bool::TRUE
                );
            }
            (world, handles)
        }

        let (world_plain, handles_plain) = grid_world(false);
        let (world_region, handles_region) = grid_world(true);
        assert_eq!(
            world_get_region_body_count(
                world_region,
                Vec3 {
                    x: 30.0,
                    y: 100.0,
                    z: 30.0
                },
                60.0
            ),
            N as u32,
            "the region index must cover the whole grid, or the test proves nothing"
        );

        // Only the first frame is compared bit for bit: the region world has
        // force clearing off, so from the second frame on its one-shot force
        // accumulates (a persistent force) while the plain world's is spent.
        // The first frame is the one where both regimes are still identical,
        // and it is enough to prove the region path (spatial index, membership
        // scratch, journal-gated clearing) moves no body.
        for handle in &handles_plain {
            assert_eq!(
                mps_core::rapier::rigid_body::rigid_body_add_force(
                    world_plain,
                    *handle,
                    force,
                    Bool::TRUE
                ),
                Bool::TRUE
            );
        }
        for handle in &handles_region {
            assert_eq!(
                mps_core::rapier::rigid_body::rigid_body_add_force(
                    world_region,
                    *handle,
                    force,
                    Bool::TRUE
                ),
                Bool::TRUE
            );
        }
        world_step(world_plain, dt);
        world_step(world_region, dt);
        for i in 0..N {
            assert_eq!(
                pose_bits(world_plain, handles_plain[i]),
                pose_bits(world_region, handles_region[i]),
                "body {i}: the region world must match the plain world bit for bit"
            );
        }

        // Then both worlds step on, so the per-step scratch reuse and the
        // journal-gated clearing run over many frames with a live region and
        // a full body set (the plain world keeps clearing its one-shot forces
        // through the journal; the region world keeps its spatial index warm).
        for _ in 1..STEPS {
            for handle in &handles_plain {
                mps_core::rapier::rigid_body::rigid_body_add_force(
                    world_plain,
                    *handle,
                    force,
                    Bool::TRUE,
                );
            }
            for handle in &handles_region {
                mps_core::rapier::rigid_body::rigid_body_add_force(
                    world_region,
                    *handle,
                    force,
                    Bool::TRUE,
                );
            }
            world_step(world_plain, dt);
            world_step(world_region, dt);
        }

        // Closed form on the plain world (force cleared every step). The fork's
        // staged solver integrates the external forces in real substeps of
        // `dt / num_solver_iterations`, so the velocity after step k is exactly
        // k * a * dt while the position carries the substep correction
        // (iters + 1) / (2 * iters) on top of the classic semi-implicit sum.
        // Both constants come from the world's own integration parameters.
        let mut params = [0.0f64; 3];
        assert_eq!(
            world_get_integration_parameters(world_plain, params.as_mut_ptr(), 3),
            3
        );
        let iters = params[1];
        assert!(iters >= 1.0);
        let substep_correction = (iters + 1.0) / (2.0 * iters);
        let mass = mps_core::rapier::rigid_body::rigid_body_get_mass(world_plain, handles_plain[0]);
        assert!(mass > 0.0);
        let n = STEPS as f64;
        let expected_vx = n * force.x * dt / mass;
        let expected_vy = g * dt * n;
        let carried = n * (n - 1.0) / 2.0 + substep_correction * n;
        for (i, handle) in handles_plain.iter().enumerate() {
            let (t, v) = pose(world_plain, *handle);
            let x0 = (i % 16) as f64 * 4.0;
            let y0 = 100.0 + (i % 3) as f64;
            let expected_x = x0 + force.x * dt * dt / mass * carried;
            let expected_y = y0 + g * dt * dt * carried;
            assert!(
                (v.x - expected_vx).abs() < 1e-9,
                "body {i}: vx {} != {expected_vx}",
                v.x
            );
            assert!(
                (v.y - expected_vy).abs() < 1e-9,
                "body {i}: vy {} != {expected_vy}",
                v.y
            );
            assert!(
                (t.x - expected_x).abs() < 1e-9,
                "body {i}: x {} != {expected_x}",
                t.x
            );
            assert!(
                (t.y - expected_y).abs() < 1e-9,
                "body {i}: y {} != {expected_y}",
                t.y
            );
        }

        world_destroy(world_plain);
        world_destroy(world_region);
    }

    #[test]
    fn double_buffer_allocates_read_region() {
        const MIN_DATA: u64 = 8 * 192 + 8 * 176 + 4 * 160;
        let world = world_create(Vec3::default());
        assert!(!world.is_null());
        assert_eq!(world_double_buffer_create(world, 4096), Bool::TRUE);

        let read = read_data(world);
        assert_ne!(read as u64, 0);
        assert_eq!(u32_at(read, 0), 0x4d505352);
        assert_eq!(u32_at(read, 4), 1);
        assert_eq!(u32_at(read, 8), 128);
        assert_eq!(u64_at(read, 16), 128 + MIN_DATA + 4096);
        assert_eq!(u64_at(read, 24), MIN_DATA);
        assert_eq!(u64_at(read, 32), 4096);
        assert_eq!(u32_at(read, 40), 8);
        assert_eq!(u32_at(read, 44), 8);
        assert_eq!(u32_at(read, 48), 4);
        assert_eq!(u64_at(read, 56), 128);
        assert_eq!(u64_at(read, 64), 128 + 8 * 112);
        assert_eq!(u64_at(read, 72), 128 + 8 * 112 + 8 * 64);
        assert_eq!(u64_at(read, 80), 128 + 8 * 112 + 8 * 64 + 8 * 80);
        assert_eq!(u64_at(read, 88), 128 + 8 * 112 + 8 * 64 + 8 * 80 + 8 * 112);
        assert_eq!(u64_at(read, 96), 128 + MIN_DATA);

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
        let read = read_data(world);
        assert_eq!(u32_at(read, 40), 32);
        assert_eq!(u64_at(read, 32), 4096);
        assert_eq!(u64_at(read, 16), 128 + 32 * 192 + 8 * 176 + 4 * 160 + 4096);

        // Removing bodies shrinks one step to half once count is at most 1/4 capacity.
        for handle in handles.drain(..9) {
            assert_eq!(
                mps_core::rapier::rigid_body::world_remove_rigid_body(world, handle, Bool::TRUE),
                Bool::TRUE
            );
        }
        let read = read_data(world);
        assert_eq!(u32_at(read, 40), 16);
        assert_eq!(u64_at(read, 16), 128 + 16 * 192 + 8 * 176 + 4 * 160 + 4096);

        // Removing the rest shrinks all the way in one check (count 0 -> min).
        for handle in handles.drain(..) {
            mps_core::rapier::rigid_body::world_remove_rigid_body(world, handle, Bool::TRUE);
        }
        let read = read_data(world);
        assert_eq!(u32_at(read, 40), 8);
        assert_eq!(u64_at(read, 16), 128 + MIN_DATA + 4096);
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
        let read = read_data(world);
        assert_ne!(read as u64, 0);
        // Body hot: x, y, z. Section offsets come from the read header.
        let body_hot = u64_at(read, 56) as usize;
        let x = unsafe { read.add(body_hot).cast::<f64>().read_unaligned() };
        let y = unsafe { read.add(body_hot + 8).cast::<f64>().read_unaligned() };
        let z = unsafe { read.add(body_hot + 16).cast::<f64>().read_unaligned() };
        assert!((x - 5.0).abs() < 1e-12);
        assert!((y - 6.0).abs() < 1e-12);
        assert!((z - 7.0).abs() < 1e-12);

        // Cold body section comes from the header too.
        let body_cold = u64_at(read, 72) as usize;
        let updated = unsafe { *read.add(body_cold) };
        assert_eq!(updated, 1, "first frame must mark cold data updated");
        let cold_handle = unsafe { read.add(body_cold + 8).cast::<u64>().read_unaligned() };
        assert_eq!(cold_handle, handle);

        // Nothing cold changed: the next frame must clear the update flag.
        world_step(world, 1.0 / 60.0);
        let read = read_data(world);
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

        let read = read_data(world);
        let body_hot = u64_at(read, 56) as usize;
        let collider_hot = u64_at(read, 64) as usize;
        let body_cold = u64_at(read, 72) as usize;
        let collider_cold = u64_at(read, 80) as usize;
        // Body hot: X/Y/Z, identity quat, linvel, angvel, type, flags.
        assert!(
            (f64_at(read, body_hot) - 1.0).abs() < 1e-12,
            "x={}",
            f64_at(read, body_hot)
        );
        assert!((f64_at(read, body_hot + 8) - 2.0).abs() < 1e-12);
        assert!((f64_at(read, body_hot + 16) - 3.0).abs() < 1e-12);
        assert!((f64_at(read, body_hot + 24)).abs() < 1e-12);
        assert!((f64_at(read, body_hot + 32)).abs() < 1e-12);
        assert!((f64_at(read, body_hot + 40)).abs() < 1e-12);
        assert!((f64_at(read, body_hot + 48) - 1.0).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 56).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 64).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 72).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 80).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 88).abs() < 1e-12);
        assert!(f64_at(read, body_hot + 96).abs() < 1e-12);
        assert_eq!(u32_at(read, body_hot + 104), 0, "dynamic body type");
        assert_ne!(u32_at(read, body_hot + 108) & 2, 0, "enabled flag");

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
        assert!((f64_at(read, collider_hot) - 1.0).abs() < 1e-12);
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
        let read = read_data(world);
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
