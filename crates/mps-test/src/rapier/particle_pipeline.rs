//! Mirror tests for `mps-core/src/rapier/particle_pipeline.rs`.
//!
//! These pin the ABI of the heterogeneous particle pipeline: the stack-mode /
//! SIMD / parallelism switches must not change the physics, the statistics must
//! describe the step that ran, the GPU switch must be reversible only until a
//! latch closes it, and every refusal must name an error code.

#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{
        ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_UNSUPPORTED,
    };
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
    use mps_core::rapier::fluid_sph::{fluid_add_particle, fluid_create, fluid_step};
    use mps_core::rapier::particle_pipeline::{
        FluidBackendReport, FluidGpuDetails, FluidPipelineStats, MPS_FLUID_BACKEND_CPU_PARALLEL,
        MPS_FLUID_BACKEND_CPU_SCALAR, MPS_FLUID_BACKEND_CPU_SIMD, MPS_FLUID_BACKEND_GPU,
        MPS_FLUID_GPU_MODE_AUTO, MPS_FLUID_GPU_MODE_OFF, MPS_FLUID_GPU_OK,
        MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED, MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES,
        MPS_FLUID_SOA_DENSITY, MPS_FLUID_SOA_MASS, MPS_FLUID_SOA_POSITION, MPS_FLUID_SOA_VELOCITY,
        MPS_FLUID_STACK_MODE_PER_CELL, MPS_FLUID_STACK_MODE_PER_PARTICLE, fluid_copy_cpu_reason,
        fluid_copy_gpu_driver, fluid_copy_gpu_name, fluid_disable_gpu,
        fluid_force_field_add_point_gravity, fluid_force_field_add_uniform,
        fluid_force_field_add_vortex, fluid_force_field_add_wind, fluid_force_field_clear,
        fluid_force_field_clear_mask, fluid_force_field_count, fluid_force_field_remove,
        fluid_force_field_set_mask, fluid_force_field_transient_count, fluid_get_backend,
        fluid_get_gpu_details, fluid_get_gpu_mode, fluid_get_pipeline_stats, fluid_get_stack_mode,
        fluid_read_particle_state, fluid_read_soa_scalar, fluid_read_soa_vector,
        fluid_set_gpu_adapter_policy, fluid_set_gpu_mode, fluid_set_gpu_threshold,
        fluid_set_pipeline_limits, fluid_set_stack_mode, fluid_set_step_options,
        particle_pipeline_lane_width, particle_pipeline_simd_available, world_disable_fluid_gpu,
    };
    use mps_core::rapier::world::{world_create, world_destroy};
    use std::ptr;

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

    /// An SPH fluid with no gravity and no pressure stiffness, so a particle that
    /// has no neighbour simply keeps its velocity.
    fn new_fluid(world: *mut WorldHandle) -> u32 {
        let id = fluid_create(world, 0.0, 0.0, 0.0, 1.0, 0.0, 1000.0, 0.0, 0.0);
        assert_ne!(id, u32::MAX, "fluid_create failed");
        id
    }

    /// A `columns x columns x columns` lattice at `spacing`, at rest.
    fn add_lattice(world: *mut WorldHandle, id: u32, columns: i32, spacing: f64) {
        for x in 0..columns {
            for y in 0..columns {
                for z in 0..columns {
                    let index = fluid_add_particle(
                        world,
                        id,
                        x as f64 * spacing,
                        y as f64 * spacing,
                        z as f64 * spacing,
                        0.0,
                        0.0,
                        0.0,
                        1.0,
                    );
                    assert_ne!(index, u32::MAX, "fluid_add_particle failed");
                }
            }
        }
    }

    fn read_pos(world: *const WorldHandle, id: u32, index: u32) -> Vec3 {
        let mut pos = Vec3 {
            x: f64::NAN,
            y: f64::NAN,
            z: f64::NAN,
        };
        let ok = fluid_read_particle_state(
            world,
            id,
            index,
            &mut pos,
            ptr::null_mut(),
            ptr::null_mut(),
            ptr::null_mut(),
        );
        assert_eq!(ok, Bool::TRUE, "fluid_read_particle_state failed");
        pos
    }

    fn read_vel(world: *const WorldHandle, id: u32, index: u32) -> Vec3 {
        let mut vel = Vec3 {
            x: f64::NAN,
            y: f64::NAN,
            z: f64::NAN,
        };
        let ok = fluid_read_particle_state(
            world,
            id,
            index,
            ptr::null_mut(),
            &mut vel,
            ptr::null_mut(),
            ptr::null_mut(),
        );
        assert_eq!(ok, Bool::TRUE, "fluid_read_particle_state failed");
        vel
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1.0e-9
    }

    #[test]
    fn defaults_are_per_cell_simd_and_parallel() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_get_stack_mode(world, id),
            MPS_FLUID_STACK_MODE_PER_CELL
        );
        assert_eq!(fluid_get_gpu_mode(world, id), MPS_FLUID_GPU_MODE_AUTO);
        assert!(
            particle_pipeline_lane_width() >= 1,
            "the lane width must be at least one"
        );
        assert_eq!(
            particle_pipeline_simd_available(),
            Bool::TRUE,
            "the std build compiles the explicit simd kernels"
        );
        world_destroy(world);
    }

    #[test]
    fn stack_modes_do_not_change_the_physics() {
        let left = new_world();
        let left_id = new_fluid(left);
        assert_eq!(
            fluid_set_stack_mode(left, left_id, MPS_FLUID_STACK_MODE_PER_CELL),
            Bool::TRUE
        );
        add_lattice(left, left_id, 3, 0.5);
        let right = new_world();
        let right_id = new_fluid(right);
        assert_eq!(
            fluid_set_stack_mode(right, right_id, MPS_FLUID_STACK_MODE_PER_PARTICLE),
            Bool::TRUE
        );
        add_lattice(right, right_id, 3, 0.5);

        for _ in 0..20 {
            assert_eq!(fluid_step(left, left_id, 1.0 / 120.0), Bool::TRUE);
            assert_eq!(fluid_step(right, right_id, 1.0 / 120.0), Bool::TRUE);
        }
        for index in 0..27 {
            let a = read_pos(left, left_id, index);
            let b = read_pos(right, right_id, index);
            assert!(
                close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z),
                "particle {index} diverged between the stack modes: ({}, {}, {}) vs ({}, {}, {})",
                a.x,
                a.y,
                a.z,
                b.x,
                b.y,
                b.z
            );
        }
        world_destroy(left);
        world_destroy(right);
    }

    #[test]
    fn simd_and_scalar_kernels_agree() {
        let simd = new_world();
        let simd_id = new_fluid(simd);
        assert_eq!(
            fluid_set_step_options(
                simd,
                simd_id,
                MPS_FLUID_STACK_MODE_PER_CELL,
                Bool::TRUE,
                Bool::TRUE,
                Bool::FALSE
            ),
            Bool::TRUE
        );
        add_lattice(simd, simd_id, 3, 0.5);

        let scalar = new_world();
        let scalar_id = new_fluid(scalar);
        assert_eq!(
            fluid_set_step_options(
                scalar,
                scalar_id,
                MPS_FLUID_STACK_MODE_PER_CELL,
                Bool::FALSE,
                Bool::FALSE,
                Bool::FALSE
            ),
            Bool::TRUE
        );
        add_lattice(scalar, scalar_id, 3, 0.5);

        for _ in 0..20 {
            assert_eq!(fluid_step(simd, simd_id, 1.0 / 120.0), Bool::TRUE);
            assert_eq!(fluid_step(scalar, scalar_id, 1.0 / 120.0), Bool::TRUE);
        }
        for index in 0..27 {
            let a = read_pos(simd, simd_id, index);
            let b = read_pos(scalar, scalar_id, index);
            assert!(
                close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z),
                "particle {index} diverged between the simd and scalar kernels"
            );
        }
        world_destroy(simd);
        world_destroy(scalar);
    }

    #[test]
    fn parallel_and_serial_passes_agree() {
        let parallel = new_world();
        let parallel_id = new_fluid(parallel);
        assert_eq!(
            fluid_set_step_options(
                parallel,
                parallel_id,
                MPS_FLUID_STACK_MODE_PER_CELL,
                Bool::FALSE,
                Bool::TRUE,
                Bool::FALSE
            ),
            Bool::TRUE
        );
        add_lattice(parallel, parallel_id, 3, 0.5);

        let serial = new_world();
        let serial_id = new_fluid(serial);
        assert_eq!(
            fluid_set_step_options(
                serial,
                serial_id,
                MPS_FLUID_STACK_MODE_PER_CELL,
                Bool::FALSE,
                Bool::FALSE,
                Bool::FALSE
            ),
            Bool::TRUE
        );
        add_lattice(serial, serial_id, 3, 0.5);

        for _ in 0..20 {
            assert_eq!(fluid_step(parallel, parallel_id, 1.0 / 120.0), Bool::TRUE);
            assert_eq!(fluid_step(serial, serial_id, 1.0 / 120.0), Bool::TRUE);
        }
        for index in 0..27 {
            let a = read_pos(parallel, parallel_id, index);
            let b = read_pos(serial, serial_id, index);
            assert!(
                close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z),
                "particle {index} diverged between the parallel and serial passes"
            );
        }
        world_destroy(parallel);
        world_destroy(serial);
    }

    #[test]
    fn limits_reject_zero_cells_and_skip_an_oversized_cloud() {
        let world = new_world();
        let id = new_fluid(world);
        // Zero cell limits cannot be honoured; a zero particle cap means "no cap".
        assert_eq!(
            fluid_set_pipeline_limits(world, id, 0, 0, 4096, 65536),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            fluid_set_pipeline_limits(world, id, 0, 256, 4096, 65536),
            Bool::TRUE
        );

        add_lattice(world, id, 2, 0.5);
        assert_eq!(
            fluid_set_pipeline_limits(world, id, 2, 256, 4096, 65536),
            Bool::TRUE
        );
        // 8 particles against a cap of 2: the step is skipped, so nothing moves.
        let before = read_pos(world, id, 0);
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        let after = read_pos(world, id, 0);
        assert_eq!(before.x, after.x);
        assert_eq!(before.y, after.y);
        assert_eq!(before.z, after.z);
        world_destroy(world);
    }

    #[test]
    fn unknown_ids_and_null_worlds_report_their_codes() {
        let world = new_world();
        let id = new_fluid(world);

        assert_eq!(
            fluid_set_stack_mode(world, id + 7, MPS_FLUID_STACK_MODE_PER_CELL),
            Bool::FALSE
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_NOT_FOUND);

        assert_eq!(
            fluid_set_stack_mode(world, id, 42),
            Bool::FALSE,
            "an unknown mode is rejected"
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            ERR_INVALID_ARGUMENT
        );

        assert_eq!(fluid_get_stack_mode(world, id + 7), u32::MAX);
        assert_eq!(fluid_get_gpu_mode(world, id + 7), u32::MAX);

        let mut stats = FluidPipelineStats::default();
        assert_eq!(
            fluid_get_pipeline_stats(world, id + 7, &mut stats),
            Bool::FALSE
        );
        assert_eq!(
            fluid_get_pipeline_stats(world, id, ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_NULL_POINTER);

        let null_world: *mut WorldHandle = ptr::null_mut();
        assert_eq!(
            fluid_set_stack_mode(null_world, id, MPS_FLUID_STACK_MODE_PER_CELL),
            Bool::FALSE
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_NULL_POINTER);
        world_destroy(world);
    }

    #[test]
    fn stats_describe_a_dense_cloud() {
        let world = new_world();
        let id = new_fluid(world);
        add_lattice(world, id, 3, 0.4);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut stats = FluidPipelineStats::default();
        assert_eq!(fluid_get_pipeline_stats(world, id, &mut stats), Bool::TRUE);
        assert_eq!(stats.particles, 27);
        assert!(
            stats.pairs > 0,
            "a 3x3x3 lattice at 0.4 must have neighbours"
        );
        assert!(stats.stack_pushes > 0, "the pair stage must push work");
        assert!(stats.stack_pops > 0, "the pair stage must pop work");
        assert_eq!(
            stats.stack_overflows, 0,
            "the current fork never spills, so this field stays zero"
        );
        assert!(stats.cells > 0);
        assert!(stats.work_items > 0);
        assert!(stats.lanes >= 1);
        assert_eq!(stats.kernel_invocations, stats.pairs);
        assert_eq!(stats.gpu, Bool::FALSE, "these tests run on the cpu");
        assert!(
            matches!(
                stats.backend,
                MPS_FLUID_BACKEND_CPU_SIMD | MPS_FLUID_BACKEND_CPU_PARALLEL
            ),
            "unexpected backend {}",
            stats.backend
        );
        assert_ne!(stats.backend, MPS_FLUID_BACKEND_GPU);
        world_destroy(world);
    }

    #[test]
    fn the_backend_report_names_a_reason_for_every_cpu_step() {
        let world = new_world();
        let id = new_fluid(world);
        // Below the 512-particle default threshold, so the GPU is never probed.
        add_lattice(world, id, 2, 0.5);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut report = FluidBackendReport::default();
        assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
        assert_eq!(report.gpu, Bool::FALSE);
        assert_ne!(
            report.cpu_reason, MPS_FLUID_GPU_OK,
            "a cpu step must say why it is not on a gpu"
        );
        assert_eq!(report.has_device, Bool::FALSE);

        let mut text = vec![0_i8; 64];
        let needed = fluid_copy_cpu_reason(world, id, text.as_mut_ptr(), text.len() as u32);
        assert!(needed > 1, "the reason is a non-empty string");
        world_destroy(world);
    }

    #[test]
    fn a_large_cloud_reports_whether_the_gpu_feature_is_compiled_in() {
        let world = new_world();
        let id = new_fluid(world);
        // 729 particles, above the GPU threshold: the pipeline now resolves the
        // backend instead of short-circuiting on the cloud size.
        add_lattice(world, id, 9, 0.4);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut report = FluidBackendReport::default();
        assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
        if report.gpu == Bool::TRUE {
            assert_eq!(report.cpu_reason, MPS_FLUID_GPU_OK);
            assert_eq!(report.has_device, Bool::TRUE);
            let mut details = FluidGpuDetails::default();
            assert_eq!(fluid_get_gpu_details(world, id, &mut details), Bool::TRUE);
            assert!(details.name_bytes > 1, "the adapter must have a name");
            assert!((0..=4).contains(&details.device_class));
            // The name copy reports the needed size, then fills a big-enough
            // buffer exactly once.
            let needed = fluid_copy_gpu_name(world, id, ptr::null_mut(), 0);
            assert_eq!(needed, details.name_bytes);
            let mut name = vec![0_i8; needed as usize];
            assert_eq!(
                fluid_copy_gpu_name(world, id, name.as_mut_ptr(), needed),
                needed
            );
            assert_eq!(name[needed as usize - 1], 0, "the copy is terminated");
            assert_eq!(
                fluid_copy_gpu_driver(world, id, ptr::null_mut(), 0),
                details.driver_bytes
            );
        } else {
            assert_ne!(report.cpu_reason, MPS_FLUID_GPU_OK);
            if cfg!(feature = "gpu") {
                assert_ne!(
                    report.cpu_reason, MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED,
                    "a gpu build must fail with a real device reason, not the feature one"
                );
            } else {
                assert_eq!(
                    report.cpu_reason,
                    MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED
                );
            }
        }
        let mut details = FluidGpuDetails::default();
        let details_ok = fluid_get_gpu_details(world, id, &mut details);
        if report.gpu == Bool::FALSE {
            assert_eq!(details_ok, Bool::FALSE);
            assert_eq!(mps_core::rapier::error::last_error_code(), ERR_UNSUPPORTED);
            let mut name = vec![0_i8; 8];
            assert_eq!(
                fluid_copy_gpu_name(world, id, name.as_mut_ptr(), name.len() as u32),
                0
            );
            assert_eq!(
                fluid_copy_gpu_driver(world, id, name.as_mut_ptr(), name.len() as u32),
                0
            );
        }
        world_destroy(world);
    }

    #[test]
    fn the_gpu_switch_is_reversible_until_a_latch_closes_it() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_set_gpu_mode(world, id, MPS_FLUID_GPU_MODE_OFF),
            Bool::TRUE
        );
        assert_eq!(fluid_get_gpu_mode(world, id), MPS_FLUID_GPU_MODE_OFF);
        assert_eq!(
            fluid_set_gpu_mode(world, id, MPS_FLUID_GPU_MODE_AUTO),
            Bool::TRUE,
            "the plain switch can be turned back on"
        );
        assert_eq!(fluid_get_gpu_mode(world, id), MPS_FLUID_GPU_MODE_AUTO);

        assert_eq!(fluid_disable_gpu(world, id), Bool::TRUE);
        assert_eq!(fluid_get_gpu_mode(world, id), MPS_FLUID_GPU_MODE_OFF);
        assert_eq!(
            fluid_set_gpu_mode(world, id, MPS_FLUID_GPU_MODE_AUTO),
            Bool::FALSE,
            "the per-fluid latch is one-way"
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_UNSUPPORTED);

        // A fluid created after the world-wide latch starts on the cpu already.
        assert_eq!(world_disable_fluid_gpu(world), Bool::TRUE);
        let fresh = new_fluid(world);
        assert_eq!(fluid_get_gpu_mode(world, fresh), MPS_FLUID_GPU_MODE_OFF);
        assert_eq!(
            fluid_set_gpu_mode(world, fresh, MPS_FLUID_GPU_MODE_AUTO),
            Bool::FALSE
        );
        world_destroy(world);
    }

    #[test]
    fn gpu_threshold_and_adapter_policy_are_accepted() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_set_gpu_adapter_policy(world, id, Bool::TRUE, Bool::FALSE, Bool::TRUE),
            Bool::TRUE
        );
        // A threshold above the cloud size keeps the step on the cpu in every
        // build, and the reason is the size rather than the build or a driver.
        assert_eq!(fluid_set_gpu_threshold(world, id, 1_000_000), Bool::TRUE);
        add_lattice(world, id, 9, 0.4);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);
        let mut report = FluidBackendReport::default();
        assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
        assert_eq!(report.gpu, Bool::FALSE);
        assert_eq!(
            report.cpu_reason,
            MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES
        );

        // A threshold of zero means "no threshold": the step now resolves the
        // backend, which is the gpu itself when this build and machine have one.
        assert_eq!(fluid_set_gpu_threshold(world, id, 0), Bool::TRUE);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);
        assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
        if cfg!(feature = "gpu") {
            assert_ne!(
                report.cpu_reason, MPS_FLUID_GPU_UNAVAILABLE_TOO_FEW_PARTICLES,
                "the threshold no longer applies"
            );
        } else {
            assert_eq!(
                report.cpu_reason,
                MPS_FLUID_GPU_UNAVAILABLE_FEATURE_NOT_ENABLED
            );
        }
        world_destroy(world);
    }

    #[test]
    fn a_persistent_field_acts_every_step_and_a_transient_one_only_once() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_add_particle(world, id, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            0
        );
        let field = fluid_force_field_add_uniform(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -1.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        assert_ne!(field, u64::MAX, "a valid field must be registered");
        assert_eq!(fluid_force_field_count(world, id), 1);
        assert_eq!(fluid_force_field_transient_count(world, id), 0);

        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        let vel = read_vel(world, id, 0);
        assert!(
            close(vel.y, -1.0),
            "one persistent step gives v=-1, got {}",
            vel.y
        );

        // A one-shot impulse adds its acceleration exactly once.
        let impulse = fluid_force_field_add_uniform(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -1.0,
                z: 0.0,
            },
            Bool::FALSE,
        );
        assert_ne!(impulse, u64::MAX);
        assert_eq!(fluid_force_field_count(world, id), 2);
        assert_eq!(fluid_force_field_transient_count(world, id), 1);
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        let vel = read_vel(world, id, 0);
        assert!(
            close(vel.y, -3.0),
            "persistent + transient gives v=-3, got {}",
            vel.y
        );
        assert_eq!(
            fluid_force_field_count(world, id),
            1,
            "the transient field drains at the end of the step"
        );
        assert_eq!(fluid_force_field_transient_count(world, id), 0);
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        let vel = read_vel(world, id, 0);
        assert!(
            close(vel.y, -4.0),
            "the persistent field survives, got {}",
            vel.y
        );

        assert_eq!(fluid_force_field_remove(world, id, field), Bool::TRUE);
        assert_eq!(fluid_force_field_count(world, id), 0);
        assert_eq!(
            fluid_force_field_remove(world, id, field),
            Bool::FALSE,
            "removing the same field twice reports not-found"
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_NOT_FOUND);
        assert_eq!(fluid_force_field_clear(world, id), Bool::TRUE);
        world_destroy(world);
    }

    #[test]
    fn a_field_mask_restricts_the_particles_it_acts_on() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_add_particle(world, id, -5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            0
        );
        assert_eq!(
            fluid_add_particle(world, id, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            1
        );
        let field = fluid_force_field_add_uniform(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -1.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        assert_ne!(field, u64::MAX);
        assert_eq!(
            fluid_force_field_set_mask(world, id, field, 0b01),
            Bool::TRUE
        );
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        assert!(
            close(read_vel(world, id, 0).y, -1.0),
            "masked particle moves"
        );
        assert!(
            close(read_vel(world, id, 1).y, 0.0),
            "the unmasked particle must stay still"
        );

        assert_eq!(fluid_force_field_clear_mask(world, id, field), Bool::TRUE);
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        assert!(
            close(read_vel(world, id, 1).y, -1.0),
            "clearing the mask lets the field act on every particle"
        );
        world_destroy(world);
    }

    #[test]
    fn the_other_field_kinds_are_registered_and_removed() {
        let world = new_world();
        let id = new_fluid(world);
        assert_eq!(
            fluid_add_particle(world, id, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            0
        );
        let wind = fluid_force_field_add_wind(
            world,
            id,
            Vec3 {
                x: 2.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            Bool::TRUE,
        );
        let gravity = fluid_force_field_add_point_gravity(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            0.5,
            Bool::TRUE,
        );
        let vortex = fluid_force_field_add_vortex(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
            1.0,
            Bool::TRUE,
        );
        assert!(
            wind != u64::MAX && gravity != u64::MAX && vortex != u64::MAX,
            "every field kind must be registrable"
        );
        assert_eq!(fluid_force_field_count(world, id), 3);
        assert_eq!(fluid_step(world, id, 1.0), Bool::TRUE);
        let vel = read_vel(world, id, 0);
        assert!(
            vel.x.is_finite() && vel.y.is_finite() && vel.z.is_finite(),
            "the combined field set must stay finite"
        );
        assert!(vel.x > 0.0, "the wind pushes towards +x, got {}", vel.x);
        for field in [wind, gravity, vortex] {
            assert_eq!(fluid_force_field_remove(world, id, field), Bool::TRUE);
        }
        assert_eq!(fluid_force_field_count(world, id), 0);
        world_destroy(world);
    }

    #[test]
    fn the_soa_columns_match_the_particle_array() {
        let world = new_world();
        let id = new_fluid(world);
        add_lattice(world, id, 3, 0.4);
        assert_eq!(fluid_step(world, id, 1.0 / 60.0), Bool::TRUE);

        let mut positions = vec![0.0_f64; 3 * 27];
        let count = fluid_read_soa_vector(
            world,
            id,
            MPS_FLUID_SOA_POSITION,
            positions.as_mut_ptr(),
            27,
        );
        assert_eq!(count, 27);
        for index in 0..27 {
            let pos = read_pos(world, id, index as u32);
            assert!(close(positions[3 * index], pos.x));
            assert!(close(positions[3 * index + 1], pos.y));
            assert!(close(positions[3 * index + 2], pos.z));
        }

        let mut velocities = vec![0.0_f64; 3 * 27];
        assert_eq!(
            fluid_read_soa_vector(
                world,
                id,
                MPS_FLUID_SOA_VELOCITY,
                velocities.as_mut_ptr(),
                27
            ),
            27
        );
        let vel = read_vel(world, id, 0);
        assert!(close(velocities[0], vel.x));
        assert!(close(velocities[1], vel.y));

        let mut densities = vec![0.0_f64; 27];
        assert_eq!(
            fluid_read_soa_scalar(world, id, MPS_FLUID_SOA_DENSITY, densities.as_mut_ptr(), 27),
            27
        );
        let mut density = f64::NAN;
        assert_eq!(
            fluid_read_particle_state(
                world,
                id,
                0,
                ptr::null_mut(),
                ptr::null_mut(),
                &mut density,
                ptr::null_mut()
            ),
            Bool::TRUE
        );
        assert!(close(densities[0], density));

        let mut masses = vec![0.0_f64; 3];
        assert_eq!(
            fluid_read_soa_scalar(world, id, MPS_FLUID_SOA_MASS, masses.as_mut_ptr(), 3),
            3,
            "a short buffer truncates to its capacity"
        );

        // The fork's untouched neighbour column has no selector at all, so the
        // enumerator one past the last published value is rejected.
        let mut beyond = vec![0.0_f64; 27];
        assert_eq!(
            fluid_read_soa_scalar(world, id, 6, beyond.as_mut_ptr(), 27),
            0
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            ERR_INVALID_ARGUMENT
        );

        // Rejections: a vector selector on a scalar entry, a null buffer, an
        // out-of-range particle index.
        assert_eq!(
            fluid_read_soa_scalar(
                world,
                id,
                MPS_FLUID_SOA_POSITION,
                densities.as_mut_ptr(),
                27
            ),
            0
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            fluid_read_soa_vector(world, id, MPS_FLUID_SOA_POSITION, ptr::null_mut(), 27),
            0
        );
        assert_eq!(mps_core::rapier::error::last_error_code(), ERR_NULL_POINTER);
        assert_eq!(
            fluid_read_particle_state(
                world,
                id,
                27,
                ptr::null_mut(),
                ptr::null_mut(),
                ptr::null_mut(),
                ptr::null_mut()
            ),
            Bool::FALSE
        );
        assert_eq!(
            mps_core::rapier::error::last_error_code(),
            ERR_INVALID_ARGUMENT
        );
        world_destroy(world);
    }

    #[test]
    fn a_fresh_fluid_has_no_device_and_no_statistics() {
        let world = new_world();
        let id = new_fluid(world);
        let mut stats = FluidPipelineStats::default();
        assert_eq!(fluid_get_pipeline_stats(world, id, &mut stats), Bool::TRUE);
        assert_eq!(stats.particles, 0);
        assert_eq!(stats.pairs, 0);
        assert_eq!(stats.gpu, Bool::FALSE);
        assert_eq!(stats.backend, MPS_FLUID_BACKEND_CPU_SCALAR);

        let mut report = FluidBackendReport::default();
        assert_eq!(fluid_get_backend(world, id, &mut report), Bool::TRUE);
        assert_eq!(report.gpu, Bool::FALSE);
        assert_eq!(
            report.cpu_reason, MPS_FLUID_GPU_OK,
            "nothing has been decided before the first step"
        );
        assert_eq!(report.has_device, Bool::FALSE);
        world_destroy(world);
    }
}
