#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::*;
    use mps_core::rapier::mirror::*;
    use mps_core::rapier::rigid_body::*;
    use mps_core::rapier::world::*;

    fn insert_dynamic(world: *mut WorldHandle, x: f64, y: f64, z: f64) -> u64 {
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        // A dynamic body with no mass ignores gravity, so give it one.
        rigid_body_builder_set_additional_mass(builder, 1.0);
        let body = rigid_body_builder_build(builder);
        let handle = world_insert_rigid_body(world, body);
        assert_ne!(handle, 0);
        let mut pose = [x, y, z, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(
            world_update_body_poses(world, &handle, pose.as_mut_ptr(), 1, Bool::TRUE),
            1
        );
        handle
    }

    #[test]
    fn mirror_is_disabled_by_default() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        let handle = insert_dynamic(world, 0.0, 5.0, 0.0);
        world_step(world, 1.0 / 60.0);

        let mut out = [0.0f64; 7];
        assert_eq!(
            world_body_pose_mirror(world, handle, out.as_mut_ptr(), out.len() as u32),
            0,
            "a mirror that was never enabled must not publish a pose"
        );
        assert_eq!(world_mirror_tick(world), 0);
        world_destroy(world);
    }

    #[test]
    fn mirror_publishes_the_pose_of_the_completed_step() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        let handle = insert_dynamic(world, 1.0, 40.0, -2.0);
        assert_eq!(world_mirror_enable(world, 16), Bool::TRUE);

        world_step(world, 1.0 / 60.0);

        let mut out = [0.0f64; 7];
        assert_eq!(
            world_body_pose_mirror(world, handle, out.as_mut_ptr(), out.len() as u32),
            7
        );
        assert!(out[0].is_finite() && (out[0] - 1.0).abs() < 1.0e-9);
        assert!(
            out[1].is_finite() && out[1] < 40.0,
            "gravity must have moved the body down"
        );
        assert!(out[2].is_finite() && (out[2] + 2.0).abs() < 1.0e-9);
        // Identity rotation stays a unit quaternion after the snapshot round trip.
        let norm = out[3] * out[3] + out[4] * out[4] + out[5] * out[5] + out[6] * out[6];
        assert!(
            (norm - 1.0).abs() < 1.0e-12,
            "rotation is not a unit quaternion: {norm}"
        );
        assert!(world_mirror_tick(world) >= 1);
        world_destroy(world);
    }

    #[test]
    fn mirror_stats_count_bodies_beyond_the_reserved_capacity() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        let first = insert_dynamic(world, 0.0, 1.0, 0.0);
        insert_dynamic(world, 1.0, 1.0, 0.0);
        insert_dynamic(world, 2.0, 1.0, 0.0);
        assert_eq!(world_mirror_enable(world, 1), Bool::TRUE);
        world_step(world, 1.0 / 60.0);

        let mut overflow = 0u64;
        let published = world_mirror_stats(world, &mut overflow);
        assert!(
            published <= 1,
            "published {published} poses into a 1-slot mirror"
        );
        assert!(
            overflow >= 2,
            "overflow counter did not count the dropped bodies"
        );

        // The one mirrored body is still readable; the dropped ones are not.
        let mut out = [0.0f64; 7];
        assert_eq!(
            world_body_pose_mirror(world, first, out.as_mut_ptr(), out.len() as u32),
            7
        );
        assert_eq!(
            world_body_pose_mirror(world, 999_999, out.as_mut_ptr(), 7),
            0
        );
        world_destroy(world);
    }

    #[test]
    fn mirror_reads_do_not_wait_for_a_running_step() {
        // The point of the mirror is that a reader never takes the world gate,
        // so a read issued while `world_step` holds the exclusive side returns
        // immediately. A locked read would block for the whole step; the
        // per-call budget below is far above a step of this size but far below
        // the time a blocked reader would spend parked.
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        let mut handles = Vec::new();
        for index in 0..64 {
            handles.push(insert_dynamic(world, index as f64, 20.0, 0.0));
        }
        assert_eq!(world_mirror_enable(world, 128), Bool::TRUE);
        world_step(world, 1.0 / 60.0);

        let addr = world as usize;
        let start = std::sync::Arc::new(std::sync::Barrier::new(3));
        let readers: Vec<_> = (0..2)
            .map(|_| {
                let start = std::sync::Arc::clone(&start);
                let handles = handles.clone();
                std::thread::spawn(move || {
                    let world = addr as *const WorldHandle;
                    start.wait();
                    let mut worst = std::time::Duration::ZERO;
                    let mut hits = 0usize;
                    for _ in 0..2_000 {
                        for handle in &handles {
                            let mut out = [0.0f64; 7];
                            let begin = std::time::Instant::now();
                            let written = world_body_pose_mirror(
                                world,
                                *handle,
                                out.as_mut_ptr(),
                                out.len() as u32,
                            );
                            let elapsed = begin.elapsed();
                            if elapsed > worst {
                                worst = elapsed;
                            }
                            if written == 7 {
                                hits += 1;
                            } else {
                                assert_eq!(written, 0);
                            }
                            for value in out {
                                assert!(value.is_finite() || written == 0);
                            }
                        }
                    }
                    assert!(hits > 0, "the mirror never published a pose");
                    assert!(
                        worst < std::time::Duration::from_millis(50),
                        "a mirrored read took {worst:?}, which means it waited on the step gate"
                    );
                    mps_core::rapier::error::last_error_clear();
                    hits
                })
            })
            .collect();

        start.wait();
        for _ in 0..200 {
            world_step(world, 1.0 / 60.0);
        }
        for reader in readers {
            assert!(reader.join().is_ok());
        }
        world_destroy(world);
    }

    #[test]
    fn mirror_enable_rejects_an_impossible_capacity() {
        let world = world_create(Vec3::default());
        assert_eq!(world_mirror_enable(world, 0), Bool::FALSE);
        assert_eq!(
            world_mirror_enable(world, MAX_MIRROR_BODIES + 1),
            Bool::FALSE
        );
        world_destroy(world);
    }
}
