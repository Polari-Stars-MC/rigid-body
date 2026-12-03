//! A3: hole-digging wake-up stability (the data source for docs/evidence/numeric-drift.md §2).
//!
//! The MC operation with the highest frequency, "dig out the block under a stack", stresses the physics engine at two points:
//! the wake-up shock of a broken sleep chain, and the velocity spikes/penetration while the structure re-stabilizes after the hole.
//! The assertion ceiling is "the plausible free-fall limit of the potential energy released by an 8-block tower":
//!   v = sqrt(2·g·h) = sqrt(2·9.81·8) ≈ 12.5 m/s → the ceiling is 15 m/s.
//!
//! Stable-height envelope (measured in evidence): with a 4x4 base and 4 solver iterations, **8 layers are stable
//! (fully asleep) and 16 layers are unstable** - 16 layers need 12 iterations to come close to stable. Stack tests
//! always use an 8-layer tower (the height of MC's high-frequency structures); the stability envelope is asserted separately (test 4).
//!
//! Four tests: dig at the bottom, dig in the middle, dig/refill cycling, stable-height envelope.

#[cfg(test)]
mod tests {
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle, convert::pack_rigid_body_handle};
    use mps_core::rapier::rigid_body::world_remove_rigid_body;
    use mps_core::rapier::world::{
        world_apply_runtime_settings, world_create, world_destroy, world_step,
    };
    use rapier3d::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    /// RAII world wrapper (following the precedent in performance_matrix.rs; no manual drop).
    struct World(*mut WorldHandle);
    impl Drop for World {
        fn drop(&mut self) {
            world_destroy(self.0);
        }
    }

    const SPEED_LIMIT: f64 = 15.0;

    /// A side x side x height cube tower (spacing 1.001 to avoid initial interpenetration),
    /// returning (world, handle table). The handle table stores **FFI packed handles** indexed by [layer][col].
    fn build_tower(side: usize, height: usize, iters: u32) -> (World, Vec<Vec<u64>>) {
        let world = World(world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        }));
        let w = unsafe { &mut (*world.0).inner };
        // Static ground.
        w.colliders
            .insert(ColliderBuilder::cuboid(1e3, 0.5, 1e3).build());
        let mut layers = Vec::with_capacity(height);
        for layer in 0..height {
            let mut row = Vec::with_capacity(side);
            for col in 0..side {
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
        assert_eq!(
            world_apply_runtime_settings(world.0, iters, 1, 0, 0, 0, 1),
            Bool::TRUE
        );
        (world, layers)
    }

    /// Convenience accessor for the inner Rapier sets (test mirrors may touch internal state,
    /// same as `w = &mut (*world.0).inner` in performance_matrix.rs).
    /// # Safety
    /// world must be a valid pointer returned by `build_tower`.
    unsafe fn inner(world: &World) -> &mps_core::rapier::world::PhysicsWorld {
        // SAFETY: the calling contract guarantees the world pointer is valid.
        unsafe { &(*world.0).inner }
    }

    /// # Safety
    /// The world pointer must be valid.
    unsafe fn inner_mut(world: &mut World) -> &mut mps_core::rapier::world::PhysicsWorld {
        // SAFETY: the calling contract guarantees the world pointer is valid and exclusively owned.
        unsafe { &mut (*world.0).inner }
    }

    /// Tower state snapshot: the maximum |v| over all bodies and pose finiteness.
    /// # Safety
    /// The world pointer must be valid.
    unsafe fn tower_stats(world: &World) -> (f64, bool) {
        let mut max_speed = 0.0f64;
        let mut finite = true;
        // SAFETY: the world pointer is valid (see the contract above).
        for (_, b) in unsafe { inner(world) }.bodies.iter() {
            let v = b.linvel().length();
            max_speed = max_speed.max(v);
            let p = b.translation();
            finite &= p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
        }
        (max_speed, finite)
    }

    /// Dig out one block: goes through the FFI (islands/joints are pub(crate), so the test side can only remove via an entry point).
    /// # Safety
    /// The world pointer must be valid; handle must be a valid handle of this world.
    unsafe fn remove_body(world: &World, handle_raw: u64) {
        assert_eq!(
            world_remove_rigid_body(world.0, handle_raw, Bool::TRUE),
            Bool::TRUE,
            "dig target must exist"
        );
    }

    /// Test 1: dig out one block from the tower base → the layers above descend smoothly, with no velocity spike and no NaN.
    #[test]
    fn dig_under_stack_wake_smoothness() {
        let (world, layers) = build_tower(4, 8, 4);
        // Settle + sleep (evidence: 8 layers with 4 iterations are fully asleep within 200 steps).
        for _ in 0..200 {
            world_step(world.0, 1.0 / 60.0);
        }
        let (v0, finite0) = unsafe { tower_stats(&world) };
        assert!(finite0);
        assert!(v0 < 1e-3, "tower should settle to sleep, |v|max={v0:.4}");

        // Dig out the centre block of the bottom layer.
        let victim = layers[0][2];
        unsafe { remove_body(&world, victim) };

        let mut max_seen = 0.0f64;
        for _ in 0..600 {
            world_step(world.0, 1.0 / 60.0);
            let (v, finite) = unsafe { tower_stats(&world) };
            assert!(finite, "NaN/inf pose after dig");
            max_seen = max_seen.max(v);
        }
        // Ceiling on the velocity spike throughout.
        assert!(
            max_seen <= SPEED_LIMIT,
            "speed spike {max_seen:.2} m/s exceeds {SPEED_LIMIT} m/s limit"
        );
        // At the end the tower should be asleep again or its velocity decaying (no sustained bouncing).
        let (vend, _) = unsafe { tower_stats(&world) };
        assert!(
            vend < 0.5,
            "tower still bouncing after 10s, |v|max={vend:.3}"
        );
    }

    /// Test 2: dig one block out of a middle layer → the upper half descends as a whole instead of being launched by a single block.
    #[test]
    fn dig_middle_column_split_behavior() {
        let (world, layers) = build_tower(4, 8, 4);
        for _ in 0..200 {
            world_step(world.0, 1.0 / 60.0);
        }
        // Dig out the centre block of layer 4.
        let victim = layers[4][2];
        unsafe { remove_body(&world, victim) };

        let mut max_seen = 0.0f64;
        for _ in 0..600 {
            world_step(world.0, 1.0 / 60.0);
            let (v, finite) = unsafe { tower_stats(&world) };
            assert!(finite);
            max_seen = max_seen.max(v);
        }
        assert!(
            max_seen <= SPEED_LIMIT,
            "split-fall speed spike {max_seen:.2} m/s exceeds limit"
        );
    }

    /// Test 3: dig/refill cycle stress - 100 rounds of "dig one block → 50 steps → refill → 50 steps".
    /// No panic / no NaN; the tower top must not sink by more than 15% (the refilled weight compacts the gaps below,
    /// about 0.1 blocks of compression per round is allowed; the 15% ceiling over 100 rounds covers physical compaction + solver micro-settling).
    #[test]
    fn repeated_dig_fill_churn() {
        let (world, layers) = build_tower(4, 8, 4);
        for _ in 0..200 {
            world_step(world.0, 1.0 / 60.0);
        }
        unsafe {
            // Initial tower top (the y of the highest body).
            let top0 = inner(&world)
                .bodies
                .iter()
                .map(|(_, b)| b.translation().y)
                .fold(f64::NEG_INFINITY, f64::max);
            let col = 2usize;
            // Record the actual handle in that (layer, col) slot each round - the handle changes after a refill.
            let mut live = layers;
            let mut world = world;
            for cycle in 0..100 {
                let layer = cycle % 8;
                let handle = live[layer][col];
                // Dig.
                remove_body(&world, handle);
                for _ in 0..50 {
                    world_step(world.0, 1.0 / 60.0);
                }
                let (v, finite) = tower_stats(&world);
                assert!(finite, "NaN in cycle {cycle}");
                assert!(v <= SPEED_LIMIT, "churn spike {v:.2} in cycle {cycle}");
                // Refill (rebuild the body at the same position) and update the handle table.
                let w = inner_mut(&mut world);
                let h = w.bodies.insert(
                    RigidBodyBuilder::dynamic()
                        .translation(Vector::new(
                            col as f64 * 1.001,
                            0.5 + layer as f64 * 1.001,
                            0.0,
                        ))
                        .build(),
                );
                w.colliders.insert_with_parent(
                    ColliderBuilder::cuboid(0.5, 0.5, 0.5).build(),
                    h,
                    &mut w.bodies,
                );
                live[layer][col] = pack_rigid_body_handle(h);
                for _ in 0..50 {
                    world_step(world.0, 1.0 / 60.0);
                }
                let (v, finite) = tower_stats(&world);
                assert!(finite, "NaN after refill cycle {cycle}");
                assert!(v <= SPEED_LIMIT, "refill spike {v:.2} in cycle {cycle}");
            }
            // The final tower top is not below 85% of the initial height.
            let top_end = inner(&world)
                .bodies
                .iter()
                .map(|(_, b)| b.translation().y)
                .fold(f64::NEG_INFINITY, f64::max);
            assert!(
                top_end >= top0 * 0.85,
                "tower height collapsed: {top0:.2} -> {top_end:.2}"
            );
        }
    }

    /// Test 4: stable-height envelope - pin down the evidence's "8 layers stable with 4 iterations / 16 layers unstable /
    /// 16 layers nearly stable with 12 iterations". This is the basis for choosing solver iterations vs stack depth:
    /// if a large MC structure exceeds the envelope, the host should raise the iteration count via `worldApplyRuntimeSettings`.
    #[test]
    fn stack_stability_envelope() {
        let probe = |height: usize, iters: u32| -> f64 {
            let (world, _layers) = build_tower(4, height, iters);
            let mut worst = 0.0f64;
            for s in 1..=400 {
                world_step(world.0, 1.0 / 60.0);
                if s > 200 {
                    let (v, _) = unsafe { tower_stats(&world) };
                    worst = worst.max(v);
                }
            }
            worst
        };

        // 8 layers @ 4 iterations: fully asleep (the safe height for MC's high-frequency structures).
        let h8_i4 = probe(8, 4);
        assert!(
            h8_i4 < 1e-3,
            "8-layer @ 4 iters should fully sleep, |v|max={h8_i4:.4}"
        );
        // 8 layers @ 12 iterations: equally stable (redundant iterations are harmless).
        let h8_i12 = probe(8, 12);
        assert!(h8_i12 < 1e-3, "8-layer @ 12 iters drifted: {h8_i12:.4}");
        // 16 layers @ 4 iterations: **instability is allowed** (outside the envelope) - but it must be gradual
        // (|v| < 2 m/s within the first 200 steps); it must not blow up in the first step (blowing up = solver bug).
        let (world16, _) = build_tower(4, 16, 4);
        let mut early_max = 0.0f64;
        for s in 1..=200 {
            world_step(world16.0, 1.0 / 60.0);
            let (v, finite) = unsafe { tower_stats(&world16) };
            assert!(finite, "16-layer exploded to NaN at step {s}");
            early_max = early_max.max(v);
        }
        assert!(
            early_max < 2.0,
            "16-layer @ 4 iters must degrade gradually (early |v|max={early_max:.2}), not explode"
        );
        // 16 layers @ 12 iterations: nearly stable (residual jitter < 0.2 m/s).
        let h16_i12 = probe(16, 12);
        assert!(
            h16_i12 < 0.2,
            "16-layer @ 12 iters should be near-stable, |v|max={h16_i12:.4}"
        );
    }
}
