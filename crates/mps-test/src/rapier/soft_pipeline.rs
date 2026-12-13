//! Mirror tests for `mps-core/src/rapier/soft_pipeline.rs` and for the rest pose the
//! soft-body state blob carries.
//!
//! These pin the ABI of the soft-body pipeline: the switches must read back, the passes
//! must describe the step they ran on, the budget gate must turn them off and back on
//! without losing the configuration, the registries must apply and undo their forces, and
//! every refusal must name an error code. The rest-pose tests pin the other half of the
//! rapier update: a body rebuilt from a deformed pose — after a topology edit, or from a
//! saved blob in another world — must keep the rest shape it was created with, which is
//! observable as the rest column of the pipeline's SoA view.

#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED, last_error_code,
    };
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
    use mps_core::rapier::soft_body::{
        soft_body_add_distance_constraint, soft_body_apply_particle_impulse, soft_body_build_rope,
        soft_body_create, soft_body_destroy, soft_body_particle_count, soft_body_read_particles,
        soft_body_restore_state, soft_body_save_state, soft_body_state_size,
    };
    use mps_core::rapier::soft_pipeline::{
        MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL, MPS_SOFT_PIPELINE_CANCEL_MODE_OFF,
        MPS_SOFT_PIPELINE_CANCEL_THRUST, MPS_SOFT_PIPELINE_FORCE_THRUST,
        MPS_SOFT_PIPELINE_GPU_MODE_AUTO, MPS_SOFT_PIPELINE_GPU_MODE_OFF, MPS_SOFT_PIPELINE_GPU_OK,
        MPS_SOFT_PIPELINE_SOA_INV_MASS, MPS_SOFT_PIPELINE_SOA_MASS, MPS_SOFT_PIPELINE_SOA_POSITION,
        MPS_SOFT_PIPELINE_SOA_REST, SoftPipelineBackendReport, SoftPipelineBudgetReport,
        SoftPipelineConfigReport, SoftPipelineForceEntry, SoftPipelineGpuDetails,
        SoftPipelineStats, soft_pipeline_apply_env, soft_pipeline_body_range,
        soft_pipeline_clear_cancel, soft_pipeline_clear_strain_limit, soft_pipeline_disable_gpu,
        soft_pipeline_drain_transient, soft_pipeline_force_add, soft_pipeline_force_add_body,
        soft_pipeline_force_clear, soft_pipeline_force_count, soft_pipeline_force_entry,
        soft_pipeline_force_remove, soft_pipeline_force_total, soft_pipeline_get_backend,
        soft_pipeline_get_budget, soft_pipeline_get_config, soft_pipeline_get_gpu_mode,
        soft_pipeline_get_stats, soft_pipeline_gpu_globally_disabled, soft_pipeline_lane_width,
        soft_pipeline_read_edges, soft_pipeline_read_soa_scalar, soft_pipeline_read_soa_vector,
        soft_pipeline_registry_count, soft_pipeline_set_budget, soft_pipeline_set_cancel,
        soft_pipeline_set_gpu_adapter_policy, soft_pipeline_set_gpu_mode,
        soft_pipeline_set_gpu_threshold, soft_pipeline_set_push_pop,
        soft_pipeline_set_strain_limit, soft_pipeline_simd_available,
    };
    use mps_core::rapier::world::{world_create, world_destroy, world_step};

    /// The eight particles of the test rope, from `(0,0,0)` to `(0,3,0)`.
    const ROPE_PARTICLES: usize = 8;

    fn zero_gravity() -> Vec3 {
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        }
    }

    fn new_world() -> *mut WorldHandle {
        let world: *mut WorldHandle = world_create(zero_gravity());
        assert!(!world.is_null(), "world_create returned null");
        world
    }

    /// An eight-particle rope from `(0,0,0)` to `(0,3,0)`, both ends pinned, with no
    /// gravity: at rest it is a straight line, and any deviation is the solver's.
    fn new_rope(world: *mut WorldHandle) -> u32 {
        let id = soft_body_build_rope(
            world,
            0.0,
            0.0,
            0.0,
            0.0,
            3.0,
            0.0,
            ROPE_PARTICLES as u32,
            1.0,
            1.0e-6,
            8,
            1,
            1,
            0,
            0,
        );
        assert_ne!(id, u32::MAX, "rope creation failed");
        id
    }

    /// The rest pose a straight rope has: `y = 3 * i / (n - 1)`, `x = z = 0`. The SoA rest
    /// column is relative to the rest center of mass, which sits at the middle of the rope.
    fn rope_rest_y(index: usize) -> f64 {
        3.0 * index as f64 / (ROPE_PARTICLES as f64 - 1.0) - 1.5
    }

    fn positions(world: *const WorldHandle, id: u32) -> Vec<Vec3> {
        let count = soft_body_particle_count(world, id) as usize;
        let mut out = vec![
            Vec3 {
                x: f64::NAN,
                y: f64::NAN,
                z: f64::NAN,
            };
            count
        ];
        let mut inv_masses = vec![0.0f64; count];
        let written = soft_body_read_particles(
            world,
            id,
            out.as_mut_ptr(),
            inv_masses.as_mut_ptr(),
            count as u32,
        );
        assert_eq!(
            written as usize, count,
            "the body must report its particles"
        );
        out
    }

    /// One vector column of the pipeline's SoA view, `x0, y0, z0, x1, ...`.
    fn soa_column(world: *const WorldHandle, attribute: u32) -> Vec<f64> {
        let count = stats(world).particles as u32;
        let mut out = vec![f64::NAN; 3 * count as usize];
        let written = soft_pipeline_read_soa_vector(world, attribute, out.as_mut_ptr(), count);
        assert_eq!(written, count, "the whole gathered view must be read");
        out
    }

    /// The rest pose a version-3 blob ends with: a `u32` count, then one absolute position
    /// per particle, `24` bytes each. The section is found from the end, so the test does
    /// not have to mirror the rest of the record layout.
    fn read_rest_section(blob: &[u8]) -> Vec<Vec3> {
        let f64_at = |at: usize| {
            f64::from_le_bytes([
                blob[at],
                blob[at + 1],
                blob[at + 2],
                blob[at + 3],
                blob[at + 4],
                blob[at + 5],
                blob[at + 6],
                blob[at + 7],
            ])
        };
        for start in 0..blob.len().saturating_sub(3) {
            let count = u32::from_le_bytes([
                blob[start],
                blob[start + 1],
                blob[start + 2],
                blob[start + 3],
            ]) as usize;
            if start + 4 + count * 24 != blob.len() {
                continue;
            }
            let mut out = Vec::with_capacity(count);
            for index in 0..count {
                let at = start + 4 + index * 24;
                out.push(Vec3 {
                    x: f64_at(at),
                    y: f64_at(at + 8),
                    z: f64_at(at + 16),
                });
            }
            return out;
        }
        panic!("the blob does not end with a rest-pose section");
    }

    fn stats(world: *const WorldHandle) -> SoftPipelineStats {
        let mut out = SoftPipelineStats::default();
        assert_eq!(
            soft_pipeline_get_stats(world, &mut out),
            Bool::TRUE,
            "the statistics must be readable"
        );
        out
    }

    fn config(world: *const WorldHandle) -> SoftPipelineConfigReport {
        let mut out = SoftPipelineConfigReport::default();
        assert_eq!(
            soft_pipeline_get_config(world, &mut out),
            Bool::TRUE,
            "the configuration must be readable"
        );
        out
    }

    /// Bend the middle of a rope out of its rest shape, so a later rebuild has a deformed
    /// pose to confuse the rest pose with.
    fn bend(world: *mut WorldHandle, id: u32) {
        for index in 2..6u32 {
            assert_eq!(
                soft_body_apply_particle_impulse(world, id, index, 0.0, 0.0, 1.5),
                Bool::TRUE,
                "the impulse must be accepted"
            );
        }
        for _ in 0..20 {
            world_step(world, 1.0 / 60.0);
        }
        let deformed = positions(world, id);
        assert!(
            deformed[4].z.abs() > 0.05,
            "the rope must actually be deformed, z = {}",
            deformed[4].z
        );
    }

    /// Every switch must come back exactly as it was written, and an out-of-range value
    /// must be refused with a named code rather than clamped silently.
    #[test]
    fn switches_round_trip_and_refuse_bad_values() {
        let world = new_world();

        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);
        assert_eq!(
            soft_pipeline_set_strain_limit(world, 0.05, 0.5, 3),
            Bool::TRUE
        );
        assert_eq!(
            soft_pipeline_set_cancel(
                world,
                MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL,
                1.0,
                MPS_SOFT_PIPELINE_CANCEL_THRUST,
                1.0e-3,
                0.05,
                0.1,
                1.0e6,
            ),
            Bool::TRUE
        );
        assert_eq!(soft_pipeline_set_gpu_threshold(world, 128), Bool::TRUE);

        let read = config(world);
        assert_eq!(read.push_pop, Bool::TRUE);
        assert_eq!(read.has_strain_limit, Bool::TRUE);
        assert!((read.strain_limit - 0.05).abs() < 1.0e-12);
        assert!((read.strain_omega - 0.5).abs() < 1.0e-12);
        assert_eq!(read.strain_iterations, 3);
        assert_eq!(read.cancel_mode, MPS_SOFT_PIPELINE_CANCEL_MODE_GRADUAL);
        assert!((read.cancel_rate_per_s - 1.0).abs() < 1.0e-12);
        assert_eq!(read.cancel_kinds, MPS_SOFT_PIPELINE_CANCEL_THRUST);
        assert!((read.cancel_residual - 0.1).abs() < 1.0e-12);
        assert_eq!(read.min_edges, 128);
        assert_eq!(read.enabled, Bool::TRUE);

        // Out-of-range inputs are refusals, not clamps.
        assert_eq!(
            soft_pipeline_set_strain_limit(world, -0.1, 0.5, 1),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            soft_pipeline_set_strain_limit(world, 0.1, 1.5, 1),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            soft_pipeline_set_strain_limit(world, 0.1, 0.5, 0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            soft_pipeline_set_cancel(world, 99, 0.0, 0, 0.0, 0.0, 0.0, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Clearing keeps the rest of the configuration.
        assert_eq!(soft_pipeline_clear_strain_limit(world), Bool::TRUE);
        assert_eq!(soft_pipeline_clear_cancel(world), Bool::TRUE);
        let cleared = config(world);
        assert_eq!(cleared.has_strain_limit, Bool::FALSE);
        assert_eq!(cleared.cancel_mode, MPS_SOFT_PIPELINE_CANCEL_MODE_OFF);
        assert_eq!(cleared.push_pop, Bool::TRUE);
        assert_eq!(cleared.min_edges, 128);

        world_destroy(world);
    }

    /// The passes must describe the step that ran: one body, its particles, its edges, a
    /// kernel width this build really uses, and a range that matches the body.
    #[test]
    fn statistics_describe_a_gathered_body() {
        let world = new_world();
        let id = new_rope(world);

        assert!(matches!(soft_pipeline_lane_width(), 4 | 8));
        assert_eq!(soft_pipeline_simd_available(), Bool::TRUE);

        // Without any switch the pipeline gathers nothing, so the report is empty.
        world_step(world, 1.0 / 60.0);
        assert_eq!(stats(world).bodies, 0);

        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let report = stats(world);
        assert_eq!(report.bodies, 1);
        assert_eq!(report.particles, ROPE_PARTICLES as u64);
        assert!(
            report.edges >= ROPE_PARTICLES as u64 - 1,
            "a rope has at least n-1 edges, got {}",
            report.edges
        );
        assert_eq!(report.push_pop, Bool::TRUE);
        assert_eq!(report.limit_on_gpu, Bool::FALSE);

        // The body range locates the body inside the world-wide view.
        let mut first = u32::MAX;
        let mut count = 0u32;
        assert_eq!(
            soft_pipeline_body_range(world, id, &mut first, &mut count),
            Bool::TRUE
        );
        assert_eq!(first, 0);
        assert_eq!(count, ROPE_PARTICLES as u32);

        // The edge stream is readable and names existing particles.
        let edge_count = report.edges as u32;
        let mut ends_a = vec![u32::MAX; edge_count as usize];
        let mut ends_b = vec![u32::MAX; edge_count as usize];
        let mut rest = vec![0.0f64; edge_count as usize];
        let written = soft_pipeline_read_edges(
            world,
            ends_a.as_mut_ptr(),
            ends_b.as_mut_ptr(),
            rest.as_mut_ptr(),
            edge_count,
        );
        assert_eq!(written, edge_count);
        for i in 0..edge_count as usize {
            assert!(
                ends_a[i] < ROPE_PARTICLES as u32 && ends_b[i] < ROPE_PARTICLES as u32,
                "edge {i} must name particles of the body"
            );
            assert!(rest[i] > 0.0, "every rope edge has a rest length");
        }

        // The backend report names a CPU reason even though nothing was projected.
        let mut backend = SoftPipelineBackendReport::default();
        assert_eq!(soft_pipeline_get_backend(world, &mut backend), Bool::TRUE);
        assert_eq!(backend.on_gpu, Bool::FALSE);
        assert_eq!(backend.cpu_reason, MPS_SOFT_PIPELINE_GPU_OK);

        // Unknown ids are named refusals.
        assert_eq!(soft_pipeline_force_count(world, 999), u32::MAX);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert_eq!(
            soft_pipeline_body_range(world, 999, &mut first, &mut count),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        world_destroy(world);
    }

    /// The SoA view holds the body's own particles from the last gather, and its scalar
    /// columns report the masses the authority data set.
    #[test]
    fn soa_view_matches_the_authority_particles() {
        let world = new_world();
        let id = new_rope(world);
        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);
        world_step(world, 1.0 / 60.0);

        let count = stats(world).particles as u32;
        assert_eq!(count, ROPE_PARTICLES as u32);

        let soa = soa_column(world, MPS_SOFT_PIPELINE_SOA_POSITION);
        let authority = positions(world, id);
        for i in 0..count as usize {
            let p = authority[i];
            assert!((soa[3 * i] - p.x).abs() < 1.0e-9, "x of particle {i}");
            assert!((soa[3 * i + 1] - p.y).abs() < 1.0e-9, "y of particle {i}");
            assert!((soa[3 * i + 2] - p.z).abs() < 1.0e-9, "z of particle {i}");
        }

        let mut masses = vec![0.0f64; count as usize];
        let written = soft_pipeline_read_soa_scalar(
            world,
            MPS_SOFT_PIPELINE_SOA_MASS,
            masses.as_mut_ptr(),
            count,
        );
        assert_eq!(written, count);
        assert!(masses[3] > 0.0, "a free particle has a mass");

        let mut inv_masses = vec![0.0f64; count as usize];
        let written = soft_pipeline_read_soa_scalar(
            world,
            MPS_SOFT_PIPELINE_SOA_INV_MASS,
            inv_masses.as_mut_ptr(),
            count,
        );
        assert_eq!(written, count);
        // The two ends are pinned: they cannot move, whatever their mass.
        assert_eq!(inv_masses[0], 0.0);
        assert_eq!(inv_masses[ROPE_PARTICLES - 1], 0.0);
        assert!(inv_masses[3] > 0.0);

        // An attribute selector outside the enum is refused.
        let mut buffer = vec![0.0f64; 3 * count as usize];
        assert_eq!(
            soft_pipeline_read_soa_vector(world, 77, buffer.as_mut_ptr(), count),
            0
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(world);
    }

    /// A topology edit forces a rebuild of the upstream body. The rebuild must measure its
    /// elements against the pose the body was created in, not against the deformed pose it
    /// finds — that difference is visible as the rest column of the SoA view.
    #[test]
    fn a_rebuilt_body_keeps_the_rest_pose_it_was_created_in() {
        let world = new_world();
        let id = new_rope(world);
        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);

        bend(world, id);

        // Adding an edge changes the topology signature, so the next step rebuilds the
        // upstream mirror from the current (deformed) authority data.
        assert_eq!(
            soft_body_add_distance_constraint(world, id, 0, 7, 1.0e-6),
            Bool::TRUE
        );
        world_step(world, 1.0 / 60.0);

        let rest = soa_column(world, MPS_SOFT_PIPELINE_SOA_REST);
        for i in 0..ROPE_PARTICLES {
            assert!(
                rest[3 * i].abs() < 1.0e-9,
                "particle {i} of the rest pose must stay on the axis, x = {}",
                rest[3 * i]
            );
            assert!(
                rest[3 * i + 2].abs() < 1.0e-9,
                "particle {i} of the rest pose must stay on the axis, z = {}",
                rest[3 * i + 2]
            );
            assert!(
                (rest[3 * i + 1] - rope_rest_y(i)).abs() < 1.0e-9,
                "particle {i} of the rest pose must keep its spacing, y = {}",
                rest[3 * i + 1]
            );
        }

        world_destroy(world);
    }

    /// The same guarantee across a save and a restore in a different world: a version-3
    /// blob carries the rest pose, so a deformed body restored from it still measures
    /// against the shape it was built with.
    #[test]
    fn a_saved_body_keeps_its_rest_pose() {
        let world = new_world();
        let id = new_rope(world);
        bend(world, id);

        let size = soft_body_state_size(world, id);
        assert!(size > 0 && size != u32::MAX);
        let mut blob = vec![0u8; size as usize];
        assert_eq!(
            soft_body_save_state(world, id, blob.as_mut_ptr(), size),
            Bool::TRUE
        );

        let restored_world = new_world();
        let restored = soft_body_create(restored_world, zero_gravity());
        assert_ne!(restored, u32::MAX);
        assert_eq!(
            soft_body_restore_state(restored_world, restored, blob.as_ptr(), size),
            Bool::TRUE
        );
        // The restore keeps the deformation; only the rest pose is historical.
        let restored_positions = positions(restored_world, restored);
        assert!(
            restored_positions[4].z.abs() > 0.05,
            "the restored body must keep the deformed pose"
        );

        assert_eq!(
            soft_pipeline_set_push_pop(restored_world, Bool::TRUE),
            Bool::TRUE
        );
        world_step(restored_world, 1.0 / 60.0);

        let rest = soa_column(restored_world, MPS_SOFT_PIPELINE_SOA_REST);
        for i in 0..ROPE_PARTICLES {
            assert!(
                rest[3 * i].abs() < 1.0e-9,
                "particle {i} of the restored rest pose left the axis, x = {}",
                rest[3 * i]
            );
            assert!(
                rest[3 * i + 2].abs() < 1.0e-9,
                "particle {i} of the restored rest pose left the axis, z = {}",
                rest[3 * i + 2]
            );
            assert!(
                (rest[3 * i + 1] - rope_rest_y(i)).abs() < 1.0e-9,
                "particle {i} of the restored rest pose moved, y = {}",
                rest[3 * i + 1]
            );
        }

        world_destroy(restored_world);
        world_destroy(world);
    }

    /// A persistent registry force moves the body, is undone after the step, and can be
    /// inspected and removed through the ABI.
    #[test]
    fn registry_forces_apply_and_are_taken_back() {
        let world = new_world();
        let id = new_rope(world);

        let entry = soft_pipeline_force_add_body(
            world,
            id,
            MPS_SOFT_PIPELINE_FORCE_THRUST,
            Bool::TRUE,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(entry, u64::MAX, "a zero force is still a valid entry");
        assert_eq!(soft_pipeline_force_count(world, id), 1);
        assert_eq!(soft_pipeline_registry_count(world), 1);

        // A force on the free particles only: the two pinned ends cannot move.
        let moving = soft_pipeline_force_add(
            world,
            id,
            MPS_SOFT_PIPELINE_FORCE_THRUST,
            Bool::TRUE,
            1,
            6,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 4.0,
            },
        );
        assert_ne!(moving, u64::MAX);
        assert_eq!(soft_pipeline_force_count(world, id), 2);

        let mut total = Vec3 {
            x: f64::NAN,
            y: f64::NAN,
            z: f64::NAN,
        };
        assert_eq!(soft_pipeline_force_total(world, id, &mut total), Bool::TRUE);
        assert!((total.z - 24.0).abs() < 1.0e-9, "6 particles x 4 N");

        let mut described = SoftPipelineForceEntry::default();
        assert_eq!(
            soft_pipeline_force_entry(world, id, MPS_SOFT_PIPELINE_FORCE_THRUST, 1, &mut described,),
            Bool::TRUE
        );
        assert_eq!(described.first, 1);
        assert_eq!(described.count, 6);
        assert_eq!(described.persistent, Bool::TRUE);
        assert!((described.force.z - 4.0).abs() < 1.0e-12);

        let before = positions(world, id);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let after = positions(world, id);
        assert!(
            after[4].z - before[4].z > 0.005,
            "the free particles must follow the force, z = {}",
            after[4].z
        );
        // The registry is applied for the step and taken back out, so a step is counted
        // once however many steps ran.
        let report = stats(world);
        assert!(report.forced_particles >= 6);
        assert!(report.force_applied.z > 23.9);

        assert_eq!(
            soft_pipeline_force_remove(world, id, MPS_SOFT_PIPELINE_FORCE_THRUST, moving),
            Bool::TRUE
        );
        assert_eq!(soft_pipeline_force_count(world, id), 1);
        assert_eq!(
            soft_pipeline_force_remove(world, id, MPS_SOFT_PIPELINE_FORCE_THRUST, moving),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert_eq!(soft_pipeline_force_clear(world, id), Bool::TRUE);
        assert_eq!(soft_pipeline_force_count(world, id), 0);

        // A transient entry is dropped by the drain, a persistent one is not.
        assert_ne!(
            soft_pipeline_force_add(
                world,
                id,
                MPS_SOFT_PIPELINE_FORCE_THRUST,
                Bool::FALSE,
                0,
                2,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                },
            ),
            u64::MAX
        );
        assert_eq!(soft_pipeline_drain_transient(world), 1);
        assert_eq!(soft_pipeline_force_count(world, id), 0);

        // A range outside the body and an unknown body are refusals.
        assert_eq!(
            soft_pipeline_force_add(
                world,
                id,
                MPS_SOFT_PIPELINE_FORCE_THRUST,
                Bool::TRUE,
                6,
                4,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
            ),
            u64::MAX
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            soft_pipeline_force_add_body(
                world,
                999,
                MPS_SOFT_PIPELINE_FORCE_THRUST,
                Bool::TRUE,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
            ),
            u64::MAX
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        world_destroy(world);
    }

    /// The budget gate turns the passes off for a step over the cap, counts it, and turns
    /// them back on without losing the switches.
    #[test]
    fn budget_gate_skips_over_budget_steps() {
        let world = new_world();
        let _id = new_rope(world);
        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);

        // Eight particles against a cap of four.
        assert_eq!(soft_pipeline_set_budget(world, 4, 0), Bool::TRUE);
        let mut budget = SoftPipelineBudgetReport::default();
        assert_eq!(soft_pipeline_get_budget(world, &mut budget), Bool::TRUE);
        assert_eq!(budget.max_particles, 4);
        assert_eq!(budget.particles, ROPE_PARTICLES as u64);
        assert_eq!(budget.gated, Bool::TRUE);

        world_step(world, 1.0 / 60.0);
        assert_eq!(soft_pipeline_get_budget(world, &mut budget), Bool::TRUE);
        assert!(
            budget.skipped_steps >= 1,
            "the step must be counted as skipped"
        );
        assert_eq!(stats(world).bodies, 0, "a gated step gathers nothing");

        // Lifting the cap restores the passes, and the switches survived the gate.
        assert_eq!(soft_pipeline_set_budget(world, 0, 0), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        assert_eq!(soft_pipeline_get_budget(world, &mut budget), Bool::TRUE);
        assert_eq!(budget.gated, Bool::FALSE);
        assert_eq!(stats(world).bodies, 1);
        assert_eq!(config(world).push_pop, Bool::TRUE);

        // An edge cap works the same way.
        assert_eq!(soft_pipeline_set_budget(world, 0, 3), Bool::TRUE);
        assert_eq!(soft_pipeline_get_budget(world, &mut budget), Bool::TRUE);
        assert_eq!(budget.gated, Bool::TRUE);
        assert!(budget.edges >= ROPE_PARTICLES as u64 - 1);

        world_destroy(world);
    }

    /// The GPU switch is reversible only until a latch closes it.
    #[test]
    fn gpu_switch_is_reversible_only_until_a_latch() {
        let world = new_world();
        assert_eq!(
            soft_pipeline_get_gpu_mode(world),
            MPS_SOFT_PIPELINE_GPU_MODE_OFF
        );
        assert_eq!(
            soft_pipeline_set_gpu_mode(world, MPS_SOFT_PIPELINE_GPU_MODE_AUTO),
            Bool::TRUE
        );
        assert_eq!(
            soft_pipeline_get_gpu_mode(world),
            MPS_SOFT_PIPELINE_GPU_MODE_AUTO
        );
        assert_eq!(
            soft_pipeline_set_gpu_mode(world, MPS_SOFT_PIPELINE_GPU_MODE_OFF),
            Bool::TRUE
        );

        // The adapter policy belongs to the same switch: it is accepted on a live world
        // (the fields are only reachable through this entry, so there is nothing to read
        // back without a probe) and its only refusal is a null world.
        assert_eq!(
            soft_pipeline_set_gpu_adapter_policy(world, Bool::FALSE, Bool::TRUE, Bool::TRUE),
            Bool::TRUE
        );
        assert_eq!(
            soft_pipeline_set_gpu_adapter_policy(
                std::ptr::null_mut(),
                Bool::TRUE,
                Bool::FALSE,
                Bool::TRUE
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(soft_pipeline_disable_gpu(world), Bool::TRUE);
        assert_eq!(
            soft_pipeline_get_gpu_mode(world),
            MPS_SOFT_PIPELINE_GPU_MODE_OFF
        );
        assert_eq!(
            soft_pipeline_set_gpu_mode(world, MPS_SOFT_PIPELINE_GPU_MODE_AUTO),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);

        world_destroy(world);
    }

    /// A version-2 blob carries no rest pose. The pose it does carry is the only shape it
    /// describes, so a restore records it as the rest pose: otherwise the record stays
    /// empty and the first rebuild adopts whatever pose the body has reached by then, and
    /// the body forgets the shape it was saved in.
    ///
    /// The check reads the record back out through a re-saved version-3 blob, i.e. through
    /// the authority data, so no solver pass can shift it (plasticity relaxes the mirror's
    /// rest positions while it steps).
    #[test]
    fn a_version_two_blob_keeps_the_pose_it_was_saved_in() {
        let world = new_world();
        let id = new_rope(world);
        bend(world, id);
        let saved = positions(world, id);

        let size = soft_body_state_size(world, id);
        assert!(size > 0 && size != u32::MAX);
        let mut blob = vec![0u8; size as usize];
        assert_eq!(
            soft_body_save_state(world, id, blob.as_mut_ptr(), size),
            Bool::TRUE
        );
        // Version 3 appended the rest pose as the last section (`u32` count + one `Vec3`
        // per particle), so a version-2 blob is the same record cut short before it.
        let rest_section = 4 + ROPE_PARTICLES * 3 * 8;
        assert!(blob.len() > rest_section);
        let mut v2 = blob[..blob.len() - rest_section].to_vec();
        v2[2] = 2; // magic, magic, version

        let restored_world = new_world();
        let restored = soft_body_create(restored_world, zero_gravity());
        assert_ne!(restored, u32::MAX);
        assert_eq!(
            soft_body_restore_state(restored_world, restored, v2.as_ptr(), v2.len() as u32),
            Bool::TRUE
        );
        // The restore keeps the deformed pose; the rest pose it records must be that same
        // deformed pose, because that is the shape the blob was saved in.
        let restored_positions = positions(restored_world, restored);
        assert!(
            restored_positions[4].z.abs() > 0.05,
            "the restored body must keep the deformed pose"
        );

        let resaved_size = soft_body_state_size(restored_world, restored);
        let mut resaved = vec![0u8; resaved_size as usize];
        assert_eq!(
            soft_body_save_state(restored_world, restored, resaved.as_mut_ptr(), resaved_size),
            Bool::TRUE
        );
        let rest = read_rest_section(&resaved);
        assert_eq!(rest.len(), ROPE_PARTICLES);
        for (index, recorded) in rest.iter().enumerate() {
            assert!(
                (recorded.x - saved[index].x).abs() < 1.0e-12
                    && (recorded.y - saved[index].y).abs() < 1.0e-12
                    && (recorded.z - saved[index].z).abs() < 1.0e-12,
                "particle {index} of the recorded rest pose must be the saved pose, got \
                 ({}, {}, {}) instead of ({}, {}, {})",
                recorded.x,
                recorded.y,
                recorded.z,
                saved[index].x,
                saved[index].y,
                saved[index].z
            );
        }

        world_destroy(restored_world);
        world_destroy(world);
    }

    /// Removing a body drops its registry with it, so a host cannot leak forces into a
    /// dead id, and the mirror is reclaimed by the next step.
    #[test]
    fn destroying_a_body_drops_its_registry() {
        let world = new_world();
        let id = new_rope(world);
        assert_ne!(
            soft_pipeline_force_add_body(
                world,
                id,
                MPS_SOFT_PIPELINE_FORCE_THRUST,
                Bool::TRUE,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 1.0,
                },
            ),
            u64::MAX
        );
        assert_eq!(soft_pipeline_registry_count(world), 1);
        assert_eq!(soft_body_destroy(world, id), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        assert_eq!(soft_pipeline_registry_count(world), 0);
        assert_eq!(soft_pipeline_force_count(world, id), u32::MAX);
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        world_destroy(world);
    }

    /// The Java smoke fixture (`crates/mps-test/java/soft-pipeline`) reads these fields
    /// through their byte offsets, because it receives the reports as native addresses.
    /// Keep the two halves in step: a report whose layout moves must move the fixture too.
    #[test]
    fn report_offsets_match_the_java_fixture() {
        use std::mem::{offset_of, size_of};
        // The buffers the fixture allocates for one report. An undersized buffer is a
        // buffer overflow in native code, so the two sizes are pinned together.
        assert_eq!(size_of::<SoftPipelineStats>(), 192);
        assert_eq!(size_of::<SoftPipelineConfigReport>(), 96);
        assert_eq!(size_of::<SoftPipelineBudgetReport>(), 48);
        assert_eq!(size_of::<SoftPipelineForceEntry>(), 48);
        assert_eq!(size_of::<SoftPipelineBackendReport>(), 12);
        assert_eq!(size_of::<SoftPipelineGpuDetails>(), 28);

        assert_eq!(offset_of!(SoftPipelineConfigReport, push_pop), 0);
        assert_eq!(offset_of!(SoftPipelineConfigReport, has_strain_limit), 1);
        assert_eq!(offset_of!(SoftPipelineConfigReport, strain_limit), 8);
        assert_eq!(offset_of!(SoftPipelineConfigReport, gpu_mode), 28);

        assert_eq!(offset_of!(SoftPipelineStats, bodies), 0);
        assert_eq!(offset_of!(SoftPipelineStats, particles), 8);
        assert_eq!(offset_of!(SoftPipelineStats, edges), 16);
        assert_eq!(offset_of!(SoftPipelineStats, forced_particles), 24);

        assert_eq!(offset_of!(SoftPipelineBudgetReport, max_particles), 0);
        assert_eq!(offset_of!(SoftPipelineBudgetReport, max_edges), 8);
        assert_eq!(offset_of!(SoftPipelineBudgetReport, particles), 16);
        assert_eq!(offset_of!(SoftPipelineBudgetReport, edges), 24);
        assert_eq!(offset_of!(SoftPipelineBudgetReport, gated), 32);
        assert_eq!(offset_of!(SoftPipelineBudgetReport, skipped_steps), 40);

        assert_eq!(offset_of!(SoftPipelineForceEntry, id), 0);
        assert_eq!(offset_of!(SoftPipelineForceEntry, first), 8);
        assert_eq!(offset_of!(SoftPipelineForceEntry, count), 12);
        assert_eq!(offset_of!(SoftPipelineForceEntry, force), 16);
        assert_eq!(offset_of!(SoftPipelineForceEntry, persistent), 40);

        assert_eq!(offset_of!(SoftPipelineBackendReport, on_gpu), 0);
        assert_eq!(offset_of!(SoftPipelineBackendReport, cpu_reason), 4);
        assert_eq!(offset_of!(SoftPipelineBackendReport, has_device), 8);
    }

    /// The budget is measured only while a cap is configured: an uncapped world must not
    /// walk its soft bodies every step, so its report keeps the counts at zero.
    #[test]
    fn an_uncapped_world_never_measures_the_budget() {
        let world = new_world();
        let _id = new_rope(world);
        // The passes are opt-in, so enable them: the gate is observed through them.
        assert_eq!(soft_pipeline_set_push_pop(world, Bool::TRUE), Bool::TRUE);
        world_step(world, 1.0 / 60.0);

        let mut report = SoftPipelineBudgetReport::default();
        assert_eq!(soft_pipeline_get_budget(world, &mut report), Bool::TRUE);
        assert_eq!((report.max_particles, report.max_edges), (0, 0));
        assert_eq!(report.gated, Bool::FALSE);
        assert_eq!(
            (report.particles, report.edges, report.skipped_steps),
            (0, 0, 0),
            "an uncapped world must not count the data it does not bound"
        );

        // Setting a cap measures at once, so the report is honest before the next step.
        assert_eq!(
            soft_pipeline_set_budget(world, ROPE_PARTICLES as u32 - 1, 0),
            Bool::TRUE
        );
        assert_eq!(soft_pipeline_get_budget(world, &mut report), Bool::TRUE);
        assert_eq!(
            (report.max_particles, report.particles, report.edges),
            (ROPE_PARTICLES as u64 - 1, ROPE_PARTICLES as u64, 7)
        );
        assert_eq!(report.gated, Bool::TRUE);
        assert_eq!(report.skipped_steps, 0);

        // One gated step is counted, whatever the cap then decides.
        world_step(world, 1.0 / 60.0);
        assert_eq!(soft_pipeline_get_budget(world, &mut report), Bool::TRUE);
        assert_eq!(report.skipped_steps, 1);

        // Lifting the cap stops the counting and releases the passes on the next step.
        assert_eq!(soft_pipeline_set_budget(world, 0, 0), Bool::TRUE);
        assert_eq!(soft_pipeline_get_budget(world, &mut report), Bool::TRUE);
        assert_eq!(report.gated, Bool::FALSE);
        assert_eq!(report.skipped_steps, 1, "history must survive the lift");
        world_step(world, 1.0 / 60.0);
        assert_eq!(stats(world).bodies, 1, "the passes must run again");

        world_destroy(world);
    }

    /// The environment is one of two GPU switches, and saying nothing about the device
    /// must not replace what the programmatic switch asked for.
    #[test]
    fn applying_an_unset_environment_keeps_the_configured_policy() {
        // The subject here *is* the environment, so a machine that sets either variable
        // cannot run this deterministically.
        if std::env::var_os("RAPIER_SOFT_GPU").is_some()
            || std::env::var_os("RAPIER_GPU").is_some()
            || soft_pipeline_gpu_globally_disabled() == Bool::TRUE
        {
            return;
        }
        let world = new_world();
        assert_eq!(
            soft_pipeline_set_gpu_mode(world, MPS_SOFT_PIPELINE_GPU_MODE_AUTO),
            Bool::TRUE
        );
        assert_eq!(soft_pipeline_apply_env(world), Bool::TRUE);
        assert_eq!(
            soft_pipeline_get_gpu_mode(world),
            MPS_SOFT_PIPELINE_GPU_MODE_AUTO,
            "an environment that says nothing must leave the policy alone"
        );

        world_destroy(world);
    }
}
