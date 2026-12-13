#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NULL_POINTER, ERR_UNSUPPORTED, last_error_clear, last_error_code,
    };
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

    /// Read one body pose from the current-tick mirror.
    fn read_mirrored(world: *const WorldHandle, handle: u64) -> [f64; 7] {
        let mut out = [0.0f64; 7];
        assert_eq!(
            world_body_pose_mirror(world, handle, out.as_mut_ptr(), out.len() as u32),
            7
        );
        out
    }

    /// Read one body pose blended between the two most recent mirror ticks.
    fn read_blended(world: *const WorldHandle, handle: u64, alpha: f64) -> [f64; 7] {
        let mut out = [0.0f64; 7];
        assert_eq!(
            world_mirror_pose_blend(world, handle, alpha, out.as_mut_ptr(), out.len() as u32),
            7
        );
        out
    }

    fn quat_norm(pose: &[f64; 7]) -> f64 {
        (pose[3] * pose[3] + pose[4] * pose[4] + pose[5] * pose[5] + pose[6] * pose[6]).sqrt()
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
                    let mut blend_hits = 0usize;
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

                            // The blend path walks the same seqlock and both
                            // buffers, so it must never observe a torn pair:
                            // either 0 (retry budget exhausted / no snapshot)
                            // or a finite pose with a unit quaternion.
                            let mut blended = [0.0f64; 7];
                            let begin = std::time::Instant::now();
                            let blended_written = world_mirror_pose_blend(
                                world,
                                *handle,
                                0.5,
                                blended.as_mut_ptr(),
                                blended.len() as u32,
                            );
                            let elapsed = begin.elapsed();
                            if elapsed > worst {
                                worst = elapsed;
                            }
                            if blended_written == 7 {
                                blend_hits += 1;
                                for value in blended {
                                    assert!(value.is_finite());
                                }
                                let norm = blended[3] * blended[3]
                                    + blended[4] * blended[4]
                                    + blended[5] * blended[5]
                                    + blended[6] * blended[6];
                                assert!(
                                    (norm - 1.0).abs() < 1.0e-9,
                                    "the blended pose must be a unit quaternion, norm {norm}"
                                );
                            } else {
                                assert_eq!(blended_written, 0);
                            }
                        }
                    }
                    assert!(hits > 0, "the mirror never published a pose");
                    assert!(
                        blend_hits > 0,
                        "the blend path never returned a pose from the mirror"
                    );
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

    #[test]
    fn mirror_blend_interpolates_between_the_last_two_ticks() {
        // Zero gravity and no colliders, so each tick is exactly the pose the
        // test wrote and the expected midpoint is exact arithmetic.
        let world = world_create(Vec3::default());
        let handle = insert_dynamic(world, 0.0, 10.0, 0.0);
        assert_eq!(world_mirror_enable(world, 16), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let before = read_mirrored(world, handle);
        assert!((before[0]).abs() < 1.0e-12 && (before[1] - 10.0).abs() < 1.0e-12);

        // A quarter turn about Z. `world_update_body_poses` takes the published
        // `Quat { i, j, k, w }` layout, so `k` sits at index 5 and `w` at 6.
        let diagonal = std::f64::consts::FRAC_1_SQRT_2;
        let mut pose = [2.0, 10.0, 0.0, 0.0, 0.0, diagonal, diagonal];
        assert_eq!(
            world_update_body_poses(world, &handle, pose.as_mut_ptr(), 1, Bool::TRUE),
            1
        );
        world_step(world, 1.0 / 60.0);
        let after = read_mirrored(world, handle);
        assert!((after[0] - 2.0).abs() < 1.0e-12);

        // Both endpoints come back bit for bit: a renderer that renders on the
        // simulation clock must not see a slerp round-trip drift.
        assert_eq!(read_blended(world, handle, 0.0), before);
        assert_eq!(read_blended(world, handle, 1.0), after);

        let middle = read_blended(world, handle, 0.5);
        assert!((middle[0] - 1.0).abs() < 1.0e-12, "halfway in x");
        assert!(middle[2].abs() < 1.0e-12);
        // Halfway between identity and a quarter turn is an eighth turn:
        // the published layout is w first, then x, y, z.
        let eighth = std::f64::consts::PI / 8.0;
        assert!(
            (middle[3] - eighth.cos()).abs() < 1.0e-12,
            "w = {}",
            middle[3]
        );
        assert!(
            (middle[6] - eighth.sin()).abs() < 1.0e-12,
            "z = {}",
            middle[6]
        );
        assert!(middle[4].abs() < 1.0e-12 && middle[5].abs() < 1.0e-12);
        assert!((quat_norm(&middle) - 1.0).abs() < 1.0e-12);
        world_destroy(world);
    }

    #[test]
    fn mirror_blend_without_a_previous_tick_returns_the_current_pose() {
        // One publish only: nothing to interpolate from, so every alpha —
        // including the endpoint that would otherwise read the previous tick —
        // must report exactly the current pose.
        let world = world_create(Vec3::default());
        let handle = insert_dynamic(world, 3.0, 5.0, -1.0);
        assert_eq!(world_mirror_enable(world, 16), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let current = read_mirrored(world, handle);
        for alpha in [-3.0, 0.0, 0.25, 0.5, 1.0, 4.0] {
            assert_eq!(
                read_blended(world, handle, alpha),
                current,
                "alpha {alpha} with no previous tick"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn mirror_blend_clamps_alpha_to_the_two_ticks() {
        let world = world_create(Vec3::default());
        let handle = insert_dynamic(world, 0.0, 1.0, 0.0);
        assert_eq!(world_mirror_enable(world, 8), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let mut pose = [5.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(
            world_update_body_poses(world, &handle, pose.as_mut_ptr(), 1, Bool::TRUE),
            1
        );
        world_step(world, 1.0 / 60.0);

        let at_zero = read_blended(world, handle, 0.0);
        let at_one = read_blended(world, handle, 1.0);
        assert!(at_zero[0].abs() < 1.0e-12 && (at_one[0] - 5.0).abs() < 1.0e-12);
        assert_eq!(
            read_blended(world, handle, -4.0),
            at_zero,
            "alpha below 0 must clamp to the previous tick"
        );
        assert_eq!(
            read_blended(world, handle, 1.5),
            at_one,
            "alpha above 1 must clamp to the current tick"
        );
        world_destroy(world);
    }

    #[test]
    fn mirror_blend_takes_the_short_arc_for_flipped_quaternions() {
        let world = world_create(Vec3::default());
        let handle = insert_dynamic(world, 0.0, 0.0, 0.0);
        assert_eq!(world_mirror_enable(world, 8), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        // The same rotation as the identity, written with the opposite sign:
        // a naive lerp of q and -q collapses to the zero quaternion halfway.
        let mut pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0];
        assert_eq!(
            world_update_body_poses(world, &handle, pose.as_mut_ptr(), 1, Bool::TRUE),
            1
        );
        world_step(world, 1.0 / 60.0);

        let middle = read_blended(world, handle, 0.5);
        assert!(
            (quat_norm(&middle) - 1.0).abs() < 1.0e-12,
            "the blended quaternion must be unit length: {}",
            quat_norm(&middle)
        );
        assert!(
            middle[3].abs() > 0.999,
            "the short arc between q and -q is the identity rotation, got w = {}",
            middle[3]
        );
        assert!(
            middle[3] > 0.0,
            "the previous tick's sign must win so a frame does not flip"
        );
        world_destroy(world);
    }

    #[test]
    fn mirror_blend_rejects_bad_inputs() {
        let world = world_create(Vec3::default());
        let handle = insert_dynamic(world, 0.0, 1.0, 0.0);
        assert_eq!(world_mirror_enable(world, 8), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let mut out = [0.0f64; 7];

        last_error_clear();
        // Both mirror reads report a null world as ERR_NULL_POINTER. The
        // current-pose entry used to leave the accessor's message in place and
        // write nothing of its own; the two now share one contract.
        assert_eq!(
            world_body_pose_mirror(std::ptr::null(), handle, out.as_mut_ptr(), 7),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(
            world_mirror_pose_blend(
                std::ptr::null(),
                handle,
                0.5,
                out.as_mut_ptr(),
                out.len() as u32
            ),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(
            world_mirror_pose_blend(world, handle, 0.5, std::ptr::null_mut(), 7),
            0
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(
            world_mirror_pose_blend(world, handle, 0.5, out.as_mut_ptr(), 6),
            0
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            world_mirror_pose_blend(world, handle, f64::NAN, out.as_mut_ptr(), 7),
            0
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // A handle the snapshot does not carry reports the same code as the
        // current-pose read.
        assert_eq!(
            world_mirror_pose_blend(world, 999_999, 0.5, out.as_mut_ptr(), 7),
            0
        );
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);

        assert_eq!(world_mirror_disable(world), Bool::TRUE);
        assert_eq!(
            world_mirror_pose_blend(world, handle, 0.5, out.as_mut_ptr(), 7),
            0
        );
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        world_destroy(world);
    }
}
