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
        // is what a resize has to keep indivisible.
        assert_eq!(std::mem::size_of::<WorldHandle>(), 144);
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
}
