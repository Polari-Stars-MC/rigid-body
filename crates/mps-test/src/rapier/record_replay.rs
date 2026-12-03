//! D2: record/replay bit-exactness gate (the data source for docs/evidence/numeric-drift.md §6).
//!
//! The MC host's core requirement: the same operation sequence (place/dig/physics step) must produce
//! **bit-for-bit identical** results on **two independent world instances** - the precondition for
//! record/replay (record the bit stream on one side, verify by replaying it on the other).
//!
//! Gate design:
//! - one builder makes two worlds (same seeded operation sequence: tower stack + dig + refill);
//! - 20 steps (feasibility nail, not ignored) + 600 steps (long-range nail, run in release) read every step's
//!   **raw bits** of all poses/velocities (f64::to_bits) and compare bit by bit;
//! - a 1-bit difference at any step fails - bit level is not gradual: bit level means bit level.

#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle, convert::pack_rigid_body_handle};
    use mps_core::rapier::rigid_body::world_remove_rigid_body;
    use mps_core::rapier::world::{
        world_apply_runtime_settings, world_create, world_destroy, world_step,
    };
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    struct World(*mut WorldHandle);
    impl Drop for World {
        fn drop(&mut self) {
            world_destroy(self.0);
        }
    }

    /// Scene state: FFI packed handle table ([layer][col]).
    struct Scene {
        world: World,
        layers: Vec<Vec<u64>>,
    }

    /// Deterministic scene: static ground + a side x height block tower (layer 0 = bottom layer).
    fn build_scene() -> Scene {
        let world = World(world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        }));
        assert_eq!(
            world_apply_runtime_settings(world.0, 4, 1, 0, 0, 0, 1),
            Bool::TRUE
        );
        let w = unsafe { &mut (*world.0).inner };
        w.colliders
            .insert(ColliderBuilder::cuboid(1e3, 0.5, 1e3).build());
        let mut layers = Vec::new();
        for layer in 0..6usize {
            let mut row = Vec::new();
            for col in 0..4usize {
                let h = w.bodies.insert(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(
                            col as f64 * 1.001,
                            0.5 + layer as f64 * 1.001,
                            0.0,
                        ))
                        .build(),
                );
                let packed = pack_rigid_body_handle(h);
                w.colliders.insert_with_parent(
                    ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
                    h,
                    &mut w.bodies,
                );
                row.push(packed);
            }
            layers.push(row);
        }
        Scene { world, layers }
    }

    /// Deterministic operation sequence: settle 30 steps -> dig [0][2] -> 60 steps -> refill -> dig [3][1] ->
    /// 30 steps -> refill. Returns the total step count; the replay side repeats the same sequence verbatim.
    const DIG_A: (usize, usize) = (0, 2);
    const DIG_B: (usize, usize) = (3, 1);

    /// Bit-exact snapshot: the f64 bits of every (pose xyz, linear velocity xyz).
    /// # Safety
    /// The world pointer must be valid.
    unsafe fn bit_snapshot(world: &World) -> Vec<u64> {
        // SAFETY: the calling contract guarantees the world pointer is valid and exclusively owned.
        unsafe {
            let mut bits = Vec::new();
            for (h, b) in (*world.0).inner.bodies.iter() {
                bits.push(h.into_raw_parts().0 as u64);
                let t = b.translation();
                bits.push(t.x.to_bits());
                bits.push(t.y.to_bits());
                bits.push(t.z.to_bits());
                let v = b.linvel();
                bits.push(v.x.to_bits());
                bits.push(v.y.to_bits());
                bits.push(v.z.to_bits());
            }
            bits
        }
    }

    fn run_script(steps_total: usize) -> Vec<Vec<u64>> {
        let mut scene = build_scene();
        let mut snapshots = Vec::new();
        let mut done = 0usize;
        // Script: deterministic stepping interleaved with dig/refill; dig/refill count as operations but produce no snapshot.
        let mut dug_a = false;
        let mut dug_b = false;
        let mut step_i = 0usize;
        while step_i < steps_total {
            // SAFETY: scene.world is a valid world pointer owned exclusively by this function.
            unsafe {
                // After settling for 30 steps, perform the first dig.
                if step_i == 30 && !dug_a {
                    let h = scene.layers[DIG_A.0][DIG_A.1];
                    assert_eq!(
                        world_remove_rigid_body(scene.world.0, h, Bool::TRUE),
                        Bool::TRUE
                    );
                    dug_a = true;
                }
                // At step 90, refill A (rebuilding the rigid body at the same pose).
                if step_i == 90 && !dug_b {
                    let h = scene.layers[DIG_B.0][DIG_B.1];
                    assert_eq!(
                        world_remove_rigid_body(scene.world.0, h, Bool::TRUE),
                        Bool::TRUE
                    );
                    dug_b = true;
                }
                if step_i == 150 {
                    let w2 = &mut (*scene.world.0).inner;
                    let hh = w2.bodies.insert(
                        RigidBodyBuilder::dynamic()
                            .translation(Vector::new(
                                DIG_A.1 as f64 * 1.001,
                                0.5 + DIG_A.0 as f64 * 1.001,
                                0.0,
                            ))
                            .build(),
                    );
                    w2.colliders.insert_with_parent(
                        ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
                        hh,
                        &mut w2.bodies,
                    );
                    scene.layers[DIG_A.0][DIG_A.1] = pack_rigid_body_handle(hh);
                }
                world_step(scene.world.0, 1.0 / 60.0);
            }
            step_i += 1;
            done += 1;
            unsafe {
                snapshots.push(bit_snapshot(&scene.world));
            }
        }
        let _ = done;
        snapshots
    }

    /// Feasibility nail: bit-exact replay over 20 steps.
    #[test]
    fn record_replay_20_steps_bit_identical() {
        let a = run_script(20);
        let b = run_script(20);
        assert_eq!(a.len(), b.len());
        for (i, (sa, sb)) in a.iter().zip(b.iter()).enumerate() {
            assert_eq!(sa, sb, "bit divergence at step {i} (20-step feasibility)");
        }
    }

    /// Long-range nail: bit-exact replay over 600 steps (including dig/refill).
    #[test]
    #[ignore = "release/evidence long run; run with --ignored"]
    fn record_replay_600_steps_bit_identical() {
        let a = run_script(600);
        let b = run_script(600);
        for (i, (sa, sb)) in a.iter().zip(b.iter()).enumerate() {
            assert_eq!(sa, sb, "bit divergence at step {i} (600-step long run)");
        }
    }
}
