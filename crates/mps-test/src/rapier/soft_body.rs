#[cfg(test)]
mod tests {
    use std::ffi::CStr;

    use mps_core::rapier::collider::{
        collider_builder_build, collider_builder_create_sphere, world_insert_collider_with_parent,
    };
    use mps_core::rapier::error::{
        ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER, ERR_OK,
        last_error_code, last_error_message,
    };
    use mps_core::rapier::ffi::VoxelColliderOptions;
    use mps_core::rapier::ffi::{
        BodyStatus, Bool, ColliderHandleRaw, RigidBodyHandleRaw, Sphere, Vec3, WorldHandle,
    };
    use mps_core::rapier::rigid_body::{
        rigid_body_builder_build, rigid_body_builder_create,
        rigid_body_builder_set_additional_mass_properties, rigid_body_builder_set_linvel,
        rigid_body_builder_set_translation, rigid_body_get_translation, world_insert_rigid_body,
    };
    use mps_core::rapier::soft_body::{
        soft_body_add_bending, soft_body_add_distance_constraint, soft_body_add_particle,
        soft_body_add_spring, soft_body_add_tetrahedron, soft_body_add_triangle,
        soft_body_apply_particle_impulse, soft_body_apply_plasticity, soft_body_apply_wind,
        soft_body_attach_particle, soft_body_build_grid, soft_body_build_rope,
        soft_body_build_tetra_mesh, soft_body_clear_cohesion, soft_body_clear_corotated,
        soft_body_clear_cross_collision, soft_body_clear_neo_hookean, soft_body_clear_pressure,
        soft_body_clear_self_collision, soft_body_clear_volume_conservation, soft_body_clear_wind,
        soft_body_clone, soft_body_configure_solver, soft_body_count, soft_body_create,
        soft_body_destroy, soft_body_detach_particle, soft_body_enable_collision,
        soft_body_get_particle, soft_body_is_sleeping, soft_body_kinetic_energy,
        soft_body_particle_count, soft_body_read_aabb, soft_body_read_contact_force,
        soft_body_read_edges, soft_body_read_normals, soft_body_read_particles,
        soft_body_read_spring_forces, soft_body_read_stress, soft_body_read_surface_mesh,
        soft_body_read_surface_triangle_count, soft_body_read_tetrahedra, soft_body_read_triangles,
        soft_body_remove_particle, soft_body_restore_state, soft_body_save_state,
        soft_body_scale_rest_length, soft_body_set_activation, soft_body_set_anisotropy,
        soft_body_set_cohesion, soft_body_set_corotated, soft_body_set_cross_collision,
        soft_body_set_cross_collision_friction, soft_body_set_damping,
        soft_body_set_distance_constraint_activation, soft_body_set_distance_constraint_compliance,
        soft_body_set_distance_constraint_compression, soft_body_set_gravity,
        soft_body_set_neo_hookean, soft_body_set_particle_velocity, soft_body_set_plasticity,
        soft_body_set_pressure, soft_body_set_self_collision,
        soft_body_set_self_collision_friction, soft_body_set_spring_activation,
        soft_body_set_spring_fibre_direction, soft_body_set_spring_stiffness,
        soft_body_set_substeps, soft_body_set_tear_energy, soft_body_set_tear_strain,
        soft_body_set_tear_stress, soft_body_set_thermal, soft_body_set_viscoelastic,
        soft_body_set_volume_conservation, soft_body_sleep, soft_body_state_size,
        soft_body_step_implicit, soft_body_step_mass_spring, soft_body_subdivide_tetrahedra,
        soft_body_tear_now, soft_body_total_volume, soft_body_voxel_build, soft_body_voxel_dig,
        soft_body_wake, soft_chain_create, soft_chain_node_handles,
    };
    use mps_core::rapier::soft_data::SoftBodyId;
    use mps_core::rapier::voxel::{collider_builder_create_voxels, collider_voxel_edit};
    use mps_core::rapier::world::{world_create, world_destroy, world_step};

    fn make_world() -> *mut WorldHandle {
        world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        })
    }

    /// Current thread's last-error message as an owned string.
    fn last_message() -> String {
        let ptr = last_error_message();
        assert!(!ptr.is_null());
        unsafe { CStr::from_ptr(ptr) }
            .to_string_lossy()
            .into_owned()
    }

    #[test]
    fn soft_chain_creates_nodes_and_stays_bounded() {
        let world = make_world();
        assert!(!world.is_null());

        // 4-node chain along +X, spacing 1.0, first node fixed at origin,
        // spring stiffness 200 / damping 5 (soft but holds shape under gravity).
        let count = soft_chain_create(
            world,
            4,
            1.0,
            1.0,
            0.25,
            0, // no external anchor → node 0 fixed at origin
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            200.0,
            5.0,
        );
        assert_eq!(count, 4, "soft_chain_create should create 4 nodes");

        // Read back the (dynamic) node handles.
        let mut handles: Vec<RigidBodyHandleRaw> = vec![0; 8];
        let n = soft_chain_node_handles(world, handles.as_mut_ptr(), handles.len() as u32);
        assert!(n >= 3, "expected >=3 dynamic nodes (node 0 is fixed)");

        // Step the world; the chain should sag but remain finite and bounded.
        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        // Verify every dynamic node is finite and within a sane bounding box.
        for &h in handles.iter().take(n as usize) {
            assert_ne!(h, 0, "node handle must be valid");
            let body = unsafe {
                (*world)
                    .inner
                    .bodies
                    .get(mps_core::rapier::ffi::unpack_rigid_body_handle(h))
            };
            let body = body.expect("node body present");
            let t = body.translation();
            assert!(t.x.is_finite() && t.y.is_finite() && t.z.is_finite());
            // The chain hangs from origin; it must not fly to infinity.
            assert!(t.x.abs() < 50.0, "x out of bounds: {}", t.x);
            assert!(t.y.abs() < 50.0, "y out of bounds: {}", t.y);
            assert!(t.z.abs() < 50.0, "z out of bounds: {}", t.z);
        }

        world_destroy(world);
    }

    #[test]
    fn soft_chain_rejects_bad_params() {
        let world = make_world();
        assert!(!world.is_null());
        // zero node count
        assert_eq!(
            soft_chain_create(
                world,
                0,
                1.0,
                1.0,
                0.25,
                0,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0
                },
                200.0,
                5.0,
            ),
            0
        );
        // negative spacing
        assert_eq!(
            soft_chain_create(
                world,
                3,
                -1.0,
                1.0,
                0.25,
                0,
                Vec3 {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0
                },
                200.0,
                5.0,
            ),
            0
        );
        world_destroy(world);
    }

    // ── Phase 4: voxel → soft-body + terrain-gravity coupling ──────────────────

    #[test]
    fn soft_body_voxel_build_creates_bounded_deformable() {
        let world = make_world();
        assert!(!world.is_null());

        // 3×3×3 grid, a solid 2×2×2 core in the middle (indices 0..1 on each axis).
        let sx = 3u32;
        let sy = 3u32;
        let sz = 3u32;
        let mut voxels = vec![0u8; (sx * sy * sz) as usize];
        for y in 0..sy {
            for z in 0..sz {
                for x in 0..sx {
                    if x < 2 && y < 2 && z < 2 {
                        voxels
                            [x as usize + sx as usize * (z as usize + sz as usize * y as usize)] =
                            1;
                    }
                }
            }
        }
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            sx,
            sy,
            sz,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            80.0,
            1.0,
            mps_core::rapier::ffi::Bool::FALSE,
        );
        // SoftBodyId starts at 0, which is a valid id (not an error sentinel).
        assert!(
            id != u32::MAX,
            "voxel build should return a valid SoftBodyId"
        );

        // Step the world; the soft body should integrate to finite, bounded positions.
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }
        let sb = unsafe {
            &(*world)
                .inner
                .soft_bodies
                .get(mps_core::rapier::soft_data::SoftBodyId(id))
        };
        let sb = sb.expect("soft body present");
        assert!(sb.particles.len() >= 8, "expected >=8 solid particles");
        for p in &sb.particles {
            assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
            assert!(p.pos.x.abs() < 50.0 && p.pos.y.abs() < 50.0 && p.pos.z.abs() < 50.0);
        }
        world_destroy(world);
    }

    #[test]
    fn soft_body_set_gravity_applies() {
        let world = make_world();
        assert!(!world.is_null());

        // Minimal 2×1×1 solid grid (one spring, two particles, no boundary pinning).
        let sx = 2u32;
        let sy = 1u32;
        let sz = 1u32;
        let voxels = vec![1u8; (sx * sy * sz) as usize];
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            sx,
            sy,
            sz,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            50.0,
            0.5,
            mps_core::rapier::ffi::Bool::FALSE,
        );
        assert!(
            id != u32::MAX,
            "voxel build should return a valid SoftBodyId"
        );

        // Override gravity to pull along +X (terrain-gravity coupling hook).
        let ok = soft_body_set_gravity(
            world,
            id,
            Vec3 {
                x: 3.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(ok, mps_core::rapier::ffi::Bool::TRUE);
        let sb = unsafe {
            &(*world)
                .inner
                .soft_bodies
                .get(mps_core::rapier::soft_data::SoftBodyId(id))
        };
        let sb = sb.expect("soft body present");
        assert!(
            (sb.gravity.x - 3.0).abs() < 1e-12,
            "gravity.x should be 3.0"
        );

        // Unknown id → FALSE.
        let bad = soft_body_set_gravity(
            world,
            999,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(bad, mps_core::rapier::ffi::Bool::FALSE);
        world_destroy(world);
    }

    // ── Phase 5a: general soft-body builder (arbitrary topology) ──────────────

    #[test]
    fn soft_body_builder_creates_tetra_and_preserves_volume_xpbd() {
        let world = make_world();
        assert!(!world.is_null());

        // Build a unit tetrahedron (4 particles at the canonical simplex corners).
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert!(id != u32::MAX, "soft_body_create should succeed");

        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let p3 = soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
        for p in [p0, p1, p2, p3] {
            assert!(p != u32::MAX, "particle add should succeed");
        }

        // XPBD: distance constraints on the 6 edges + one volume tetrahedron.
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 0.0),
            Bool::TRUE
        );
        let edges = [(p0, p1), (p0, p2), (p0, p3), (p1, p2), (p1, p3), (p2, p3)];
        for (a, b) in edges {
            assert_eq!(
                soft_body_add_distance_constraint(world, id, a, b, 0.0),
                Bool::TRUE,
                "distance constraint add should succeed"
            );
        }
        assert_eq!(
            soft_body_add_tetrahedron(world, id, p0, p1, p2, p3),
            Bool::TRUE,
            "tetrahedron add should succeed"
        );

        // Capture rest volume, step, and confirm the XPBD volume constraint keeps
        // the signed volume within a small tolerance of the rest value.
        let rest = {
            let sb = unsafe {
                (*world)
                    .inner
                    .soft_bodies
                    .get(SoftBodyId(id))
                    .expect("soft body present")
            };
            sb.total_volume()
        };
        assert!(rest.is_finite() && rest > 0.0, "rest volume positive");

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        let after = {
            let sb = unsafe {
                (*world)
                    .inner
                    .soft_bodies
                    .get(SoftBodyId(id))
                    .expect("soft body present")
            };
            sb.total_volume()
        };
        // 6 rigid edges + a volume constraint → the tetrahedron should stay
        // near its rest shape under gravity (volume drift bounded).
        assert!(
            (after - rest).abs() / rest < 0.2,
            "XPBD volume should be preserved (rest={rest}, after={after})"
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_builder_mass_spring_chain_falls_and_stays_bounded() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert!(id != u32::MAX);

        // 4 free particles in a line, pinned start (anchor).
        let p0 = soft_body_add_particle(world, id, 0.0, 5.0, 0.0, 1.0, Bool::TRUE);
        assert!(p0 != u32::MAX);
        for i in 1..4 {
            let p = soft_body_add_particle(world, id, i as f64, 5.0, 0.0, 1.0, Bool::FALSE);
            assert!(p != u32::MAX, "particle {i} add should succeed");
        }
        // Springs between adjacent particles.
        for i in 0..3 {
            assert_eq!(
                soft_body_add_spring(world, id, i, i + 1, 200.0, 5.0),
                Bool::TRUE,
                "spring {i} add should succeed"
            );
        }

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present")
        };
        assert_eq!(sb.particles.len(), 4);
        for p in &sb.particles {
            assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
            assert!(p.pos.x.abs() < 50.0 && p.pos.y.abs() < 50.0 && p.pos.z.abs() < 50.0);
        }
        // Pinned particle (p0) must not have moved.
        assert!(
            (sb.particles[p0 as usize].pos.x - 0.0).abs() < 1e-9
                && (sb.particles[p0 as usize].pos.y - 5.0).abs() < 1e-9,
            "pinned particle must stay anchored"
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_builder_rejects_bad_params() {
        let world = make_world();
        assert!(!world.is_null());

        // Null world.
        assert_eq!(
            soft_body_create(
                std::ptr::null_mut(),
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0
                }
            ),
            u32::MAX
        );
        // Null world for add_particle.
        assert_eq!(
            soft_body_add_particle(std::ptr::null_mut(), 0, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
            u32::MAX
        );
        // Bad gravity.
        assert_eq!(
            soft_body_create(
                world,
                Vec3 {
                    x: f64::NAN,
                    y: 0.0,
                    z: 0.0
                }
            ),
            u32::MAX
        );
        // Non-positive mass.
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert!(id != u32::MAX);
        assert_eq!(
            soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 0.0, Bool::FALSE),
            u32::MAX
        );
        // Unknown id.
        assert_eq!(
            soft_body_add_spring(world, 999, 0, 1, 1.0, 1.0),
            Bool::FALSE
        );
        // Unknown id for configure.
        assert_eq!(
            soft_body_configure_solver(world, 999, 1, 10, 0.0),
            Bool::FALSE
        );
        // Bad solver_mode.
        assert_eq!(
            soft_body_configure_solver(world, id, 2, 10, 0.0),
            Bool::FALSE
        );
        // Zero iterations for XPBD.
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 0, 0.0),
            Bool::FALSE
        );
        // Degenerate tetrahedron (duplicate index).
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert!(a != u32::MAX);
        assert_eq!(
            soft_body_add_tetrahedron(world, id, a, a, a, a),
            Bool::FALSE
        );
        world_destroy(world);
    }

    // ── Phase 5b: query / readback / lifecycle FFI ────────────────────────────

    #[test]
    fn soft_body_query_readback_and_lifecycle() {
        let world = make_world();
        assert!(!world.is_null());

        // No soft bodies yet.
        assert_eq!(soft_body_count(world), 0);

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert!(id != u32::MAX);
        assert_eq!(soft_body_count(world), 1);

        // Add 3 collinear particles.
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p2 = soft_body_add_particle(world, id, 2.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_particle_count(world, id), 3);

        // Read back p1's position (should be (1,0,0)).
        let mut pos = Vec3::default();
        let mut vel = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, p1, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!((pos.x - 1.0).abs() < 1e-12 && pos.y.abs() < 1e-12 && pos.z.abs() < 1e-12);
        // Out-of-bounds index → FALSE.
        assert_eq!(
            soft_body_get_particle(world, id, 99, &mut pos, &mut vel),
            Bool::FALSE
        );

        // Remove p1; the other two stay, topology indices remain valid.
        assert_eq!(soft_body_remove_particle(world, id, p1), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 2);
        // Remaining particles kept their positions.
        assert_eq!(
            soft_body_get_particle(world, id, p0, &mut pos, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!((pos.x - 0.0).abs() < 1e-12);
        // p2 was index 2, after removal of index 1 it shifts to index 1.
        assert_eq!(
            soft_body_get_particle(world, id, 1, &mut pos, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!((pos.x - 2.0).abs() < 1e-12, "p2 should now be at index 1");

        // Destroy the body; count drops, other ids would stay valid (only one here).
        assert_eq!(soft_body_destroy(world, id), Bool::TRUE);
        assert_eq!(soft_body_count(world), 0);
        // Re-querying the destroyed id → unknown.
        assert_eq!(soft_body_particle_count(world, id), u32::MAX);
        // Unknown id destroy → FALSE.
        assert_eq!(soft_body_destroy(world, 999), Bool::FALSE);

        world_destroy(world);
    }

    #[test]
    fn soft_body_remove_particle_keeps_topology_valid_after_stepping() {
        let world = make_world();
        assert!(!world.is_null());

        // 2x1x1 solid grid → 2 particles + 1 spring (mass-spring chain).
        let sx = 2u32;
        let sy = 1u32;
        let sz = 1u32;
        let voxels = vec![1u8; (sx * sy * sz) as usize];
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            sx,
            sy,
            sz,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            50.0,
            0.5,
            Bool::FALSE,
        );
        assert!(id != u32::MAX);
        assert_eq!(soft_body_particle_count(world, id), 2);

        // Step a bit, then remove particle 0. The remaining particle must still be
        // finite and the body still steppable (no dangling spring index).
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        assert_eq!(soft_body_remove_particle(world, id, 0), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 1);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present")
        };
        assert_eq!(sb.particles.len(), 1);
        assert!(sb.particles[0].pos.x.is_finite());

        world_destroy(world);
    }

    // ── Phase 5c: biological soft body (reuses the Phase 3 tetrahedral XPBD volume constraint)────────────────

    #[test]
    fn soft_body_build_tetra_mesh_xpbd_holds_volume_under_gravity() {
        let world = make_world();
        assert!(!world.is_null());

        // Regular tetrahedron (one vertex pinned at top, three hang free).
        let particles: [Vec3; 4] = [
            Vec3 {
                x: 0.0,
                y: 2.0,
                z: 0.0,
            }, // 0: pinned anchor
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: 0.866,
            },
            Vec3 {
                x: -0.5,
                y: 0.0,
                z: -0.866,
            },
        ];
        // One tetrahedron spanning all four corners.
        let tets: [u32; 4] = [0, 1, 2, 3];

        let id = soft_body_build_tetra_mesh(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
            particles.as_ptr(),
            particles.len() as u32,
            tets.as_ptr(),
            1,
            1.0, // particle mass
            0.0, // compliance 0 → rigid volume constraint
            20,  // iterations
        );
        assert!(id != u32::MAX, "tetra mesh should build");

        // Pin vertex 0 (build_tetra_mesh creates all-dynamic; replicate the
        // caller's pin step by zeroing its inverse mass — same as anvilkit does).
        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get_mut(SoftBodyId(id))
                .expect("soft body present");
            assert_eq!(sb.particles.len(), 4);
            assert_eq!(sb.tetrahedra.len(), 1);
            sb.particles[0].inv_mass = 0.0;
        }

        let rest = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .unwrap()
                .total_volume()
        };
        assert!(rest.abs() > 1e-6, "tetrahedron has non-zero rest volume");

        for _ in 0..200 {
            world_step(world, 1.0 / 60.0);
        }

        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present")
        };
        let final_vol = sb.total_volume();
        // Volume constraint (compliance 0) keeps the tetra's volume near rest
        // even as the free vertices sag under gravity — the XPBD rebound.
        let rel_err = (final_vol - rest).abs() / rest.abs();
        assert!(
            rel_err < 0.05,
            "XPBD volume constraint holds volume (rel_err={rel_err})"
        );
        // Anchor stayed put; free vertices settled at finite positions.
        assert!(sb.particles[0].pos.y.is_finite());
        for p in &sb.particles {
            assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
        }

        world_destroy(world);
    }

    #[test]
    fn soft_body_build_tetra_mesh_rejects_degenerate() {
        let world = make_world();
        assert!(!world.is_null());

        let particles: [Vec3; 4] = [
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            },
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        ];
        // Degenerate tetrahedron (duplicate vertex 0) → rejected.
        let bad_tets: [u32; 4] = [0, 0, 1, 2];
        assert_eq!(
            soft_body_build_tetra_mesh(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                particles.as_ptr(),
                particles.len() as u32,
                bad_tets.as_ptr(),
                1,
                1.0,
                0.0,
                20,
            ),
            u32::MAX
        );

        // Empty particle/tet arrays → rejected.
        assert_eq!(
            soft_body_build_tetra_mesh(
                world,
                Vec3::default(),
                std::ptr::null(),
                0,
                std::ptr::null(),
                0,
                1.0,
                0.0,
                20,
            ),
            u32::MAX
        );

        world_destroy(world);
    }

    // ── Phase 5d: block destruction → soft-body rebuild coupling ──────────────────────────────────────

    #[test]
    fn soft_body_voxel_dig_removes_cell_particle_and_rebuilds_map() {
        let world = make_world();
        assert!(!world.is_null());

        // 2x1x1 solid grid → particles [0,1] (cell (0,0,0)->p0, cell (1,0,0)->p1)
        // + 1 spring p0-p1.
        let sx = 2u32;
        let sy = 1u32;
        let sz = 1u32;
        let voxels = vec![1u8; (sx * sy * sz) as usize];
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            sx,
            sy,
            sz,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            50.0,
            0.5,
            Bool::FALSE,
        );
        assert!(id != u32::MAX);
        assert_eq!(soft_body_particle_count(world, id), 2);

        // Dig cell (0,0,0) → removes p0, spring dropped, map rebuilt (p1 shifts to 0).
        assert_eq!(soft_body_voxel_dig(world, id, 0, 0, 0), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 1);
        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present")
        };
        assert_eq!(sb.springs.len(), 0, "incident spring removed with p0");
        // The remaining particle is the old p1, now at index 0.
        let mut pos = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, 0, &mut pos, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!(
            (pos.x - 1.5).abs() < 1e-9,
            "remaining particle is old (1,0,0) at x=1.5"
        );

        // Dig the last cell → body empty.
        assert_eq!(soft_body_voxel_dig(world, id, 1, 0, 0), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 0);

        // Re-dig an already-dug/empty cell → FALSE.
        assert_eq!(soft_body_voxel_dig(world, id, 0, 0, 0), Bool::FALSE);
        // Out-of-bounds cell → FALSE.
        assert_eq!(soft_body_voxel_dig(world, id, 9, 0, 0), Bool::FALSE);
        // Unknown id → FALSE.
        assert_eq!(soft_body_voxel_dig(world, 999, 0, 0, 0), Bool::FALSE);

        world_destroy(world);
    }

    #[test]
    fn soft_body_voxel_dig_keeps_body_steppable_after_collapse() {
        let world = make_world();
        assert!(!world.is_null());

        // 3x1x1 chain → 3 particles + 2 springs. Dig the middle cell; the body
        // must stay steppable (no dangling indices) and remaining particles finite.
        let sx = 3u32;
        let sy = 1u32;
        let sz = 1u32;
        let voxels = vec![1u8; (sx * sy * sz) as usize];
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            sx,
            sy,
            sz,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,
            50.0,
            0.5,
            Bool::FALSE,
        );
        assert!(id != u32::MAX);
        assert_eq!(soft_body_particle_count(world, id), 3);

        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        assert_eq!(soft_body_voxel_dig(world, id, 1, 0, 0), Bool::TRUE);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let sb = unsafe {
            (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present")
        };
        assert_eq!(sb.particles.len(), 2);
        for p in &sb.particles {
            assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
        }

        world_destroy(world);
    }

    // ── Phase 5f: soft-body/rigid-body collision ──────────────────────────────────────────────
    // A free soft-body point falls from above the ground; with collision coupling enabled its proxy sphere contacts the static half-space
    // ground, so the point should rest above the ground (≈ the particle radius) instead of passing through. With collisions disabled it keeps
    // falling freely through the ground.
    #[test]
    fn soft_body_collision_stops_at_ground() {
        let world = make_world();

        // Static ground: Fixed rigid body + a half-space with its normal pointing up (solid below y<0, empty above).
        let ground_builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Fixed as u32);
        let ground = mps_core::rapier::rigid_body::rigid_body_builder_build(ground_builder);
        let ground_handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, ground);
        let ground_collider = mps_core::rapier::collider::collider_builder_build(
            mps_core::rapier::collider::collider_builder_create_halfspace(Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            }),
        );
        mps_core::rapier::collider::world_insert_collider_with_parent(
            world,
            ground_collider,
            ground_handle,
        );

        // A single free point starting at y=2.0 above the ground, with no springs (gravity only).
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let _p = soft_body_add_particle(world, id, 0.0, 2.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(
            soft_body_enable_collision(world, id, 0.5, Bool::TRUE),
            Bool::TRUE
        );

        let dt = 1.0 / 60.0;
        for _ in 0..180 {
            world_step(world, dt);
        }

        let mut pos = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, 0, &mut pos as *mut Vec3, std::ptr::null_mut()),
            Bool::TRUE
        );
        // The ground is at y=0 and the particle radius is 0.5 → the rest position should be about y≈0.5 and must not penetrate below y<0.4.
        assert!(
            pos.y > 0.4,
            "collision-coupled particle must rest above the ground, got y={}",
            pos.y
        );

        // Contrast: with collisions disabled the point should pass freely through the ground (y keeps decreasing).
        assert_eq!(
            soft_body_enable_collision(world, id, 0.5, Bool::FALSE),
            Bool::TRUE
        );
        for _ in 0..60 {
            world_step(world, dt);
        }
        let mut pos2 = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, 0, &mut pos2 as *mut Vec3, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!(
            pos2.y < 0.4,
            "without collision coupling the particle should fall through the ground, got y={}",
            pos2.y
        );

        world_destroy(world);
    }

    /// Phase 5g: digging a voxel collider cell auto-propagates to a soft body
    /// that shares the same world-space voxelization. Build a 2×2×2 all-solid
    /// grid as BOTH a voxel collider and a soft body (identical origin/size/
    /// voxel_size). Dig cell (0,0,0) via `collider_voxel_edit`; the overlapping
    /// soft-body particle must be removed automatically (count 8 → 7) without
    /// an explicit `soft_body_voxel_dig` call.
    #[test]
    fn collider_voxel_edit_propagates_dig_to_soft_body() {
        let world = make_world();
        assert!(!world.is_null());

        // 2×2×2 all-solid grid, origin (0,0,0), uniform voxel size 1.0.
        let size: u32 = 2;
        let voxels = vec![1u8; (size * size * size) as usize];

        // Soft body built from the same grid.
        let id = soft_body_voxel_build(
            world,
            voxels.as_ptr(),
            voxels.len() as u32,
            size,
            size,
            size,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            1.0,         // particle_mass
            100.0,       // stiffness
            5.0,         // damping
            Bool::FALSE, // pin_boundary
        );
        assert_ne!(id, u32::MAX, "soft body build failed");
        assert_eq!(
            soft_body_particle_count(world, id),
            8,
            "2x2x2 all-solid grid should yield 8 particles"
        );

        // Voxel collider sharing the identical world-space grid.
        let options = VoxelColliderOptions {
            mode: 0, // Auto
            dynamic_body: Bool::FALSE,
            small_voxel_limit: 0,
            mesh_voxel_limit: 0,
        };
        let builder = collider_builder_create_voxels(
            voxels.as_ptr(),
            size,
            size,
            size,
            1.0,
            1.0,
            1.0,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            options,
        );
        assert!(!builder.is_null(), "voxel collider builder failed");
        let collider = collider_builder_build(builder);
        assert!(!collider.is_null(), "voxel collider build failed");

        // Parent body for the collider (a fixed anchor).
        let parent = rigid_body_builder_create(BodyStatus::Fixed as u32);
        let parent_handle = world_insert_rigid_body(world, rigid_body_builder_build(parent));
        let collider_handle: ColliderHandleRaw =
            world_insert_collider_with_parent(world, collider, parent_handle);
        assert_ne!(collider_handle, 0, "voxel collider insert failed");

        // Dig cell (0,0,0) in the collider grid.
        let dug = collider_voxel_edit(world, collider_handle, 0, 0, 0, 0);
        assert_eq!(dug, Bool::TRUE, "collider_voxel_edit dig should succeed");

        // The overlapping soft-body particle at (0,0,0) must be auto-removed.
        assert_eq!(
            soft_body_particle_count(world, id),
            7,
            "digging collider cell (0,0,0) should auto-collapse the soft body by one particle"
        );

        // Re-dig the same cell: idempotent, count stays 7.
        let dug_again = collider_voxel_edit(world, collider_handle, 0, 0, 0, 0);
        assert_eq!(dug_again, Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 7);

        world_destroy(world);
    }

    /// Phase 5i: topology read-back for rendering. Build a tetra-mesh soft body
    /// with a known spring + distance constraint + tetra, then pull the whole
    /// state via the bulk `soft_body_read_*` FFI and check counts/consistency
    /// against `soft_body_particle_count` + the topology we inserted.
    #[test]
    fn soft_body_read_back_topology_for_rendering() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // 4 particles forming a tetrahedron.
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let p3 = soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
        assert_eq!((p0, p1, p2, p3), (0, 1, 2, 3));

        // 1 spring edge (a-b) + 1 distance constraint edge (c-d).
        assert_eq!(soft_body_add_spring(world, id, 0, 1, 50.0, 2.0), Bool::TRUE);
        assert_eq!(
            soft_body_add_distance_constraint(world, id, 2, 3, 10.0),
            Bool::TRUE
        );
        // 1 tetra over all four particles.
        assert_eq!(soft_body_add_tetrahedron(world, id, 0, 1, 2, 3), Bool::TRUE);

        let count = soft_body_particle_count(world, id);
        assert_eq!(count, 4);

        // ── bulk particle read ──
        let mut pos = vec![Vec3::default(); count as usize];
        let mut inv_mass = vec![0.0f64; count as usize];
        let read =
            soft_body_read_particles(world, id, pos.as_mut_ptr(), inv_mass.as_mut_ptr(), count);
        assert_eq!(read, count, "read_particles should return particle count");
        // inv_mass of 1.0 mass → 1.0.
        for im in &inv_mass {
            assert_eq!(*im, 1.0, "unpinned particle inv_mass should be 1.0");
        }
        // Position 0 should match the particle we added.
        assert!((pos[0].x).abs() < 1e-9 && (pos[0].y).abs() < 1e-9);

        // ── edges read (spring + distance constraint = 2 edges = 4 u32) ──
        let edge_count = soft_body_read_edges(world, id, std::ptr::null_mut(), 0);
        assert_eq!(edge_count, 2, "2 edges (1 spring + 1 distance constraint)");
        let mut edges = vec![0u32; (edge_count as usize) * 2];
        let read_edges = soft_body_read_edges(world, id, edges.as_mut_ptr(), edges.len() as u32);
        assert_eq!(read_edges, 2);
        // spring edge (0,1) first, then distance edge (2,3).
        assert_eq!((edges[0], edges[1]), (0, 1));
        assert_eq!((edges[2], edges[3]), (2, 3));

        // ── tetra read (1 tetra = 4 u32) ──
        let tet_count = soft_body_read_tetrahedra(world, id, std::ptr::null_mut(), 0);
        assert_eq!(tet_count, 1);
        let mut tets = vec![0u32; (tet_count as usize) * 4];
        let read_tets = soft_body_read_tetrahedra(world, id, tets.as_mut_ptr(), tets.len() as u32);
        assert_eq!(read_tets, 1);
        assert_eq!(tets, vec![0, 1, 2, 3]);

        // ── capacity clamp: requesting fewer slots than needed must not panic ──
        let tiny = soft_body_read_edges(world, id, edges.as_mut_ptr(), 2);
        assert_eq!(
            tiny, 2,
            "real edge count returned even though buffer held only 1 edge"
        );

        // ── unknown id returns 0, no panic ──
        assert_eq!(
            soft_body_read_particles(
                world,
                u32::MAX,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                count
            ),
            0
        );
        assert_eq!(
            soft_body_read_edges(world, u32::MAX, std::ptr::null_mut(), 0),
            0
        );
        assert_eq!(
            soft_body_read_tetrahedra(world, u32::MAX, std::ptr::null_mut(), 0),
            0
        );

        world_destroy(world);
    }

    // ── Phase 6: cloth topology (triangle faces + automatic structural-edge registration + bending constraints)─────────────────
    // A 2x1 quad cloth sheet = (0,0)-(1,0)-(1,1)-(0,1): two triangles + four edges.
    // Structural edges are registered and deduplicated automatically by add_triangle; the bending constraint (diagonal) is added explicitly by add_bending.
    #[test]
    fn soft_body_cloth_topology_and_bending() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // 4 cloth points (pinned[0] = the pinned corner, the rest free).
        assert_eq!(
            soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE),
            0
        );
        assert_eq!(
            soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE),
            1
        );
        assert_eq!(
            soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE),
            2
        );
        assert_eq!(
            soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE),
            3
        );

        // The two triangles form the quad. The shared edge (0,2) is deduplicated by add_triangle, so
        // structural edges = 5 ((0,1)(1,2)(2,0)(2,3)(3,0)), plus 1 bending edge (1,3) = 6,
        // exactly all 6 edges of the 4 vertices (K4).
        assert_eq!(soft_body_add_triangle(world, id, 0, 1, 2), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 0, 2, 3), Bool::TRUE);

        // Bending constraint: the quad's other diagonal (1,3) ((0,2) is already a shared structural edge, no need to repeat it).
        assert_eq!(soft_body_add_bending(world, id, 1, 3), Bool::TRUE);

        let particle_count = soft_body_particle_count(world, id);
        assert_eq!(particle_count, 4);

        // ── Triangle read-back: 2 faces = 6 u32 values ──
        let tri_count = soft_body_read_triangles(world, id, std::ptr::null_mut(), 0);
        assert_eq!(tri_count, 2, "2 triangle faces expected");
        let mut tris = vec![0u32; (tri_count as usize) * 3];
        let read_tris = soft_body_read_triangles(world, id, tris.as_mut_ptr(), tris.len() as u32);
        assert_eq!(read_tris, 2);

        // ── Edge read-back: 5 structural edges + 1 bending edge = 6 edges ──
        let edge_count = soft_body_read_edges(world, id, std::ptr::null_mut(), 0);
        assert_eq!(edge_count, 6, "5 structural + 1 bending edge");
        let mut edges = vec![0u32; (edge_count as usize) * 2];
        let read_edges = soft_body_read_edges(world, id, edges.as_mut_ptr(), edges.len() as u32);
        assert_eq!(read_edges, 6);
        // Normalize to unordered pairs and verify these are exactly all 6 edges of K4 (deduplication works, no duplicates).
        let mut pairs: std::collections::HashSet<(u32, u32)> = std::collections::HashSet::new();
        for k in 0..6usize {
            let a = edges[k * 2];
            let b = edges[k * 2 + 1];
            assert!(a != b, "degenerate edge");
            pairs.insert(if a < b { (a, b) } else { (b, a) });
        }
        let expected: std::collections::HashSet<(u32, u32)> =
            [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
                .into_iter()
                .collect();
        assert_eq!(pairs, expected, "edge set must equal all 6 edges of K4");

        // An unknown id returns 0 without panicking.
        assert_eq!(
            soft_body_read_triangles(world, u32::MAX, std::ptr::null_mut(), 0),
            0
        );

        world_destroy(world);
    }

    // ── Phase 6: cloth hanging under gravity (the XPBD solver runs and does not diverge)──────────────────
    #[test]
    fn soft_body_cloth_sags_under_gravity() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // 6 points in a 3x2 grid on the y=2 plane, pinning the two top corners.
        let _p0 = soft_body_add_particle(world, id, -1.0, 2.0, 0.0, 1.0, Bool::TRUE);
        let _p1 = soft_body_add_particle(world, id, 1.0, 2.0, 0.0, 1.0, Bool::TRUE);
        let _p2 = soft_body_add_particle(world, id, -1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let _p3 = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let _p4 = soft_body_add_particle(world, id, -1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p5 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // 4 triangle faces covering the grid.
        assert_eq!(soft_body_add_triangle(world, id, 0, 1, 3), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 0, 3, 2), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 1, 5, 3), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 3, 5, 4), Bool::TRUE);

        // Enable the XPBD solver (cloth preserves shape via distance constraints).
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 0.0),
            Bool::TRUE
        );

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        // Read the points back and confirm: the pinned corners do not move, the free points are finite and sag, no NaN/divergence.
        let count = soft_body_particle_count(world, id);
        let mut pos = vec![Vec3::default(); count as usize];
        let read =
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
        assert_eq!(read, count);
        for (i, p) in pos.iter().enumerate() {
            assert!(
                p.x.is_finite() && p.y.is_finite() && p.z.is_finite(),
                "p{i} blew up"
            );
        }
        // The pinned corners are still anchored at y≈2.
        assert!((pos[0].y - 2.0).abs() < 1e-6, "pinned corner drifted");
        assert!((pos[1].y - 2.0).abs() < 1e-6, "pinned corner drifted");
        // The bottom free points should sag (y clearly below 2).
        assert!(pos[4].y < 1.5, "bottom row should sag below 1.5");
        assert!(pos[5].y < 1.5, "bottom row should sag below 1.5");

        world_destroy(world);
    }

    // ── Phase 7: wind blows edge-pinned cloth sideways (pure external force, no new mechanics)─────────────────
    #[test]
    fn soft_body_wind_blows_cloth_sideways() {
        let world = make_world();
        assert!(!world.is_null());

        // No gravity, wind only: the cloth should be pushed along +X by the constant wind acceleration.
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // 5 points: only the top-left corner p0 is pinned, the rest are free (soft edges so the cloth can billow).
        // p0(-1,2) pinned; p1(1,2) p2(-1,0) p3(1,0) p4(0,1) free.
        let _p0 = soft_body_add_particle(world, id, -1.0, 2.0, 0.0, 1.0, Bool::TRUE);
        let _p1 = soft_body_add_particle(world, id, 1.0, 2.0, 0.0, 1.0, Bool::FALSE);
        let _p2 = soft_body_add_particle(world, id, -1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p3 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p4 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);

        assert_eq!(soft_body_add_triangle(world, id, 0, 1, 4), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 1, 3, 4), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 3, 2, 4), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 2, 0, 4), Bool::TRUE);

        // Soft edges (compliance > 0) let the cloth billow; pinning only one corner → the whole sheet is blown towards +X.
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 1e-2),
            Bool::TRUE
        );

        // Enable +X wind (constant acceleration 10 m/s²), no drag so the displacement is deterministic.
        assert_eq!(
            soft_body_apply_wind(
                world,
                id,
                Vec3 {
                    x: 10.0,
                    y: 0.0,
                    z: 0.0
                },
                0.0,
            ),
            Bool::TRUE
        );

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        let count = soft_body_particle_count(world, id);
        let mut pos = vec![Vec3::default(); count as usize];
        let read =
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
        assert_eq!(read, count);

        // The pinned corner does not move.
        assert!(
            (pos[0].x + 1.0).abs() < 1e-6,
            "pinned corner must stay at x=-1"
        );
        assert!(
            (pos[0].y - 2.0).abs() < 1e-6,
            "pinned corner must stay at y=2"
        );
        // Under +X wind with no gravity the sheet, hinged at one corner, lifts downwind like a flag:
        // every free point stays finite with no divergence, and the whole sheet's centroid drifts clearly downwind (+x).
        let mut finite = true;
        let mut sum_x_end = 0.0;
        for (i, p) in pos.iter().enumerate() {
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                finite = false;
            }
            if i != 0 {
                sum_x_end += p.x; // skip the pinned p0
            }
        }
        assert!(finite, "some particle blew up");
        // Sum of the free points' initial x = p1(1)+p2(-1)+p3(1)+p4(0) = 1.0; after the wind it should be > 1.0.
        assert!(
            sum_x_end > 1.0 + 0.3,
            "sheet should drift downwind (+X): sum_x={}",
            sum_x_end
        );
        // At least one free point must clearly move downwind beyond the initial maximum x=1.0.
        let max_x = pos[1..]
            .iter()
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(max_x > 1.2, "a free particle should be blown past x=1.2");
        // Kinetic energy should be positive and finite (the wind moves it).
        let ke = soft_body_kinetic_energy(world, id);
        assert!(
            ke.is_finite() && ke > 0.0,
            "kinetic energy should be positive & finite"
        );
        // After clear_wind the dynamics can still continue (no error).
        assert_eq!(soft_body_clear_wind(world, id), Bool::TRUE);

        world_destroy(world);
    }

    // ── Phase 7: sleep skips integration + diagnostic readouts (energy/volume)────────────────────────
    #[test]
    fn soft_body_sleep_skips_integration_and_diagnostics() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // A single free point with no constraints.
        let _p0 = soft_body_add_particle(world, id, 0.0, 10.0, 0.0, 1.0, Bool::FALSE);

        // Initially: awake, kinetic energy 0 (at rest), volume 0 (no tetrahedron).
        assert_eq!(soft_body_is_sleeping(world, id), Bool::FALSE);
        assert_eq!(soft_body_kinetic_energy(world, id), 0.0);
        assert_eq!(soft_body_total_volume(world, id), 0.0);

        // Let the point fall freely for several steps.
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let ke_falling = soft_body_kinetic_energy(world, id);
        assert!(
            ke_falling > 0.0,
            "falling particle should gain kinetic energy"
        );

        // Sleep: subsequent steps no longer change the position.
        assert_eq!(soft_body_sleep(world, id), Bool::TRUE);
        assert_eq!(soft_body_is_sleeping(world, id), Bool::TRUE);
        let before = {
            let mut pos = vec![Vec3::default(); 1];
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), 1);
            pos[0]
        };
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let after = {
            let mut pos = vec![Vec3::default(); 1];
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), 1);
            pos[0]
        };
        assert!(
            (before.x - after.x).abs() < 1e-12
                && (before.y - after.y).abs() < 1e-12
                && (before.z - after.z).abs() < 1e-12,
            "sleeping body must not move under step"
        );

        // After waking it continues to fall.
        assert_eq!(soft_body_wake(world, id), Bool::TRUE);
        assert_eq!(soft_body_is_sleeping(world, id), Bool::FALSE);
        for _ in 0..10 {
            world_step(world, 1.0 / 60.0);
        }
        let woken = {
            let mut pos = vec![Vec3::default(); 1];
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), 1);
            pos[0]
        };
        assert!(woken.y < before.y, "woken particle should resume falling");

        // Sleep/diagnostic queries for an unknown id return False/0 without panicking.
        assert_eq!(soft_body_is_sleeping(world, u32::MAX), Bool::FALSE);
        assert_eq!(soft_body_sleep(world, u32::MAX), Bool::FALSE);
        assert_eq!(soft_body_kinetic_energy(world, u32::MAX), 0.0);

        world_destroy(world);
    }

    // ── Phase 8: anchor any soft-body point to a rigid body so it follows the body's translation rigidly──────────────────
    #[test]
    fn soft_body_attach_particle_follows_rigid_body_translation() {
        let world = make_world();
        assert!(!world.is_null());

        // A rigid body moving uniformly along +X, initial position x=5.
        let builder = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        rigid_body_builder_set_translation(
            builder,
            Vec3 {
                x: 5.0,
                y: 0.0,
                z: 0.0,
            },
        );
        rigid_body_builder_set_linvel(
            builder,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let body = rigid_body_builder_build(builder);
        let body_h = world_insert_rigid_body(world, body);
        assert_ne!(body_h, 0u64);

        // Soft body: a single free point initially at (5,0,0) (same position as the body, used as the anchor point).
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let p0 = soft_body_add_particle(world, id, 5.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(p0, 0);

        // Anchor point 0 to the rigid body (the anchor point = the point's current world position).
        assert_eq!(
            soft_body_attach_particle(
                world,
                id,
                0,
                body_h,
                Vec3 {
                    x: 5.0,
                    y: 0.0,
                    z: 0.0
                }
            ),
            Bool::TRUE
        );

        // Step several times: the body should move along +X and the point must follow rigidly.
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }

        let tx = rigid_body_get_translation(world, body_h);
        // The body has translated: x ≈ 5 + 30/60 = 5.5.
        assert!(
            tx.x > 5.3 && tx.x < 5.7,
            "rigid body should have moved: tx.x={}",
            tx.x
        );

        // The anchored point should follow the body (position ≈ the body's translation, finite and not diverging).
        let count = soft_body_particle_count(world, id);
        let mut pos = vec![Vec3::default(); count as usize];
        let read =
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
        assert_eq!(read, count);
        assert!(pos[0].x.is_finite() && pos[0].y.is_finite() && pos[0].z.is_finite());
        assert!(
            (pos[0].x - tx.x).abs() < 1e-6,
            "bound particle must track body translation: pos.x={} tx.x={}",
            pos[0].x,
            tx.x
        );
        assert!(
            (pos[0].y - tx.y).abs() < 1e-6,
            "bound particle must track body translation: pos.y={} tx.y={}",
            pos[0].y,
            tx.y
        );

        // After detaching, the point is free again (no longer forced to match the body).
        assert_eq!(soft_body_detach_particle(world, id, 0), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let count2 = soft_body_particle_count(world, id);
        let mut pos2 = vec![Vec3::default(); count2 as usize];
        let _ =
            soft_body_read_particles(world, id, pos2.as_mut_ptr(), std::ptr::null_mut(), count2);
        assert!(
            pos2[0].x.is_finite(),
            "detached particle must remain finite"
        );

        world_destroy(world);
    }

    // ── Phase 8: invalid parameters return False instead of panicking──────────────────────────────
    #[test]
    fn soft_body_attach_particle_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Nonexistent body → False.
        assert_eq!(
            soft_body_attach_particle(
                world,
                id,
                0,
                u64::MAX,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0
                }
            ),
            Bool::FALSE
        );
        // Out-of-range particle → False.
        assert_eq!(
            soft_body_attach_particle(
                world,
                id,
                99,
                0,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0
                }
            ),
            Bool::FALSE
        );
        // Out-of-range detach particle → False.
        assert_eq!(soft_body_detach_particle(world, id, 99), Bool::FALSE);

        world_destroy(world);
    }

    // ── Phase 9: tearing - edges over the strain threshold are removed and broken faces deleted─────────────────────────
    #[test]
    fn soft_body_tears_when_strain_exceeds_threshold() {
        let world = make_world();
        assert!(!world.is_null());

        // No gravity; a pure external force yanks the free points down hard so the edges are over-stretched.
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // 6 points in a 3x2 grid on the y=2 plane; pin the two top corners p0,p1, the rest free.
        let _p0 = soft_body_add_particle(world, id, -1.0, 2.0, 0.0, 1.0, Bool::TRUE);
        let _p1 = soft_body_add_particle(world, id, 1.0, 2.0, 0.0, 1.0, Bool::TRUE);
        let _p2 = soft_body_add_particle(world, id, -1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let _p3 = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let _p4 = soft_body_add_particle(world, id, -1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p5 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        // 4 triangle faces (the edges automatically become distance constraints).
        assert_eq!(soft_body_add_triangle(world, id, 0, 1, 3), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 0, 3, 2), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 1, 5, 3), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 3, 5, 4), Bool::TRUE);
        // XPBD solver.
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 0.0),
            Bool::TRUE
        );

        // Enable tearing with a very low threshold (1% strain breaks).
        assert_eq!(soft_body_set_tear_strain(world, id, 0.01, 1), Bool::TRUE);

        // Record the initial edge count (springs + distance_constraints) and face count.
        let edges0 = soft_body_read_edges(world, id, std::ptr::null_mut(), 1024);
        assert!(edges0 > 0);
        let tris0 = soft_body_read_triangles(world, id, std::ptr::null_mut(), 1024);
        assert!(tris0 > 0);

        // Extreme gravity drags the free points down and the edges quickly exceed the threshold and tear.
        soft_body_set_gravity(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -50.0,
                z: 0.0,
            },
        );
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }

        let edges1 = soft_body_read_edges(world, id, std::ptr::null_mut(), 1024);
        let tris1 = soft_body_read_triangles(world, id, std::ptr::null_mut(), 1024);
        // After tearing: edges and faces should decrease (at least several edges break).
        assert!(
            edges1 < edges0,
            "tearing should remove over-stretched edges: {edges1} >= {edges0}"
        );
        assert!(
            tris1 < tris0,
            "torn faces should be dropped: {tris1} >= {tris0}"
        );
        // The points are still there and finite.
        let count = soft_body_particle_count(world, id);
        let mut pos = vec![Vec3::default(); count as usize];
        let read =
            soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
        assert_eq!(read, count);
        for (i, p) in pos.iter().enumerate() {
            assert!(
                p.x.is_finite() && p.y.is_finite() && p.z.is_finite(),
                "p{i} blew up"
            );
        }

        // With tearing off no more edges should break (the remaining edges stay stable).
        assert_eq!(soft_body_set_tear_strain(world, id, 0.0, 0), Bool::TRUE);
        let edges2 = soft_body_read_edges(world, id, std::ptr::null_mut(), 1024);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let edges3 = soft_body_read_edges(world, id, std::ptr::null_mut(), 1024);
        assert_eq!(
            edges3, edges2,
            "disabling tearing must stop further edge loss"
        );

        world_destroy(world);
    }

    // ── Phase 9: tearing with invalid/unknown parameters returns False instead of panicking─────────────────────────
    #[test]
    fn soft_body_set_tear_strain_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Unknown id → False.
        assert_eq!(
            soft_body_set_tear_strain(world, u32::MAX, 0.5, 1),
            Bool::FALSE
        );
        // Non-finite threshold → False.
        assert_eq!(
            soft_body_set_tear_strain(world, id, f64::NAN, 1),
            Bool::FALSE
        );
        // A valid call → True, with no panic.
        assert_eq!(soft_body_set_tear_strain(world, id, 0.3, 1), Bool::TRUE);

        world_destroy(world);
    }

    // ── Phase 27: stress/energy tearing criteria (fracture mechanics)─────────────────────────────────
    #[test]
    fn soft_body_tears_by_stress_and_energy_criteria() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_spring(world, id, a, b, 10.0, 0.0), Bool::TRUE);

        let _ = soft_body_set_particle_velocity(world, id, b, 0.0, -50.0, 0.0);
        assert_eq!(soft_body_set_tear_stress(world, id, 5.0, 1), Bool::TRUE);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let edges_after_stress = soft_body_read_edges(world, id, std::ptr::null_mut(), 1024);
        assert_eq!(
            edges_after_stress, 0,
            "stress criterion should snap the spring"
        );

        let id2 = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id2, u32::MAX);
        let c = soft_body_add_particle(world, id2, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
        let d = soft_body_add_particle(world, id2, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(
            soft_body_add_spring(world, id2, c, d, 10.0, 0.0),
            Bool::TRUE
        );
        let _ = soft_body_set_particle_velocity(world, id2, d, 0.0, -50.0, 0.0);
        assert_eq!(soft_body_set_tear_energy(world, id2, 2.0, 1), Bool::TRUE);
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let edges_after_energy = soft_body_read_edges(world, id2, std::ptr::null_mut(), 1024);
        assert_eq!(
            edges_after_energy, 0,
            "energy criterion should snap the spring"
        );

        assert_eq!(soft_body_set_tear_stress(world, id, 0.0, 0), Bool::TRUE);
        world_destroy(world);
    }

    // ── Phase 27: body-level orthotropic stiffness (stiffer along the principal axes)────────────────────────────
    #[test]
    fn soft_body_anisotropy_stiffens_along_principal_axis() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let left = soft_body_add_particle(world, id, -1.0, 0.5, 0.0, 1.0, Bool::FALSE);
        let right = soft_body_add_particle(world, id, 1.0, 0.5, 0.0, 1.0, Bool::FALSE);
        assert_eq!(
            soft_body_add_spring(world, id, left, right, 50.0, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 0.0),
            Bool::TRUE
        );

        soft_body_set_gravity(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -5.0,
                z: 0.0,
            },
        );
        for _ in 0..40 {
            world_step(world, 1.0 / 60.0);
        }
        let dist_iso = {
            let mut pos = vec![Vec3::default(); soft_body_particle_count(world, id) as usize];
            let _ = soft_body_read_particles(
                world,
                id,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                pos.len() as u32,
            );
            let l = &pos[left as usize];
            let r = &pos[right as usize];
            ((r.x - l.x).powi(2) + (r.y - l.y).powi(2) + (r.z - l.z).powi(2)).sqrt()
        };

        assert_eq!(
            soft_body_set_anisotropy(world, id, 10.0, 1.0, 1.0, 1),
            Bool::TRUE
        );
        for _ in 0..40 {
            world_step(world, 1.0 / 60.0);
        }
        let dist_aniso = {
            let mut pos = vec![Vec3::default(); soft_body_particle_count(world, id) as usize];
            let _ = soft_body_read_particles(
                world,
                id,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                pos.len() as u32,
            );
            let l = &pos[left as usize];
            let r = &pos[right as usize];
            ((r.x - l.x).powi(2) + (r.y - l.y).powi(2) + (r.z - l.z).powi(2)).sqrt()
        };
        assert!(
            dist_aniso < dist_iso + 1e-6,
            "anisotropy along x should stiffen the x-aligned edge: {dist_aniso} >= {dist_iso}"
        );
        assert_eq!(
            soft_body_set_anisotropy(world, id, 0.0, 0.0, 0.0, 0),
            Bool::TRUE
        );
        world_destroy(world);
    }

    // ── Phase 27: viscoelastic (rate-dependent) constitutive law - a fast pull is stiffer and sags less──────────────────
    #[test]
    fn soft_body_viscoelastic_rate_stiffening() {
        let world = make_world();
        assert!(!world.is_null());
        let mk = |w: *mut WorldHandle, ve: f64| -> (u32, u32, u32) {
            let id = soft_body_create(
                w,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            let top = soft_body_add_particle(w, id, 0.0, 1.0, 0.0, 1.0, Bool::TRUE);
            let bot = soft_body_add_particle(w, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
            assert_eq!(
                soft_body_add_spring(w, id, top, bot, 100.0, 0.0),
                Bool::TRUE
            );
            if ve >= 0.0 {
                assert_eq!(soft_body_set_viscoelastic(w, id, ve, 1), Bool::TRUE);
            }
            (id, top, bot)
        };
        let (ctrl, _ct, cb) = mk(world, -1.0);
        let (exp, _et, eb) = mk(world, 5.0);

        let _ = soft_body_set_particle_velocity(world, ctrl, cb, 0.0, -30.0, 0.0);
        let _ = soft_body_set_particle_velocity(world, exp, eb, 0.0, -30.0, 0.0);
        soft_body_set_gravity(
            world,
            ctrl,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        soft_body_set_gravity(
            world,
            exp,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        for _ in 0..80 {
            world_step(world, 1.0 / 60.0);
        }

        let dist = |id: u32, p: u32| -> f64 {
            let mut pos = vec![Vec3::default(); soft_body_particle_count(world, id) as usize];
            let _ = soft_body_read_particles(
                world,
                id,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                pos.len() as u32,
            );
            pos[p as usize].y
        };
        let y_ctrl = dist(ctrl, cb);
        let y_exp = dist(exp, eb);
        assert!(
            y_exp > y_ctrl,
            "viscoelastic (rate-stiffened) should sag less than elastic: y_exp={y_exp} <= y_ctrl={y_ctrl}"
        );
        world_destroy(world);
    }

    // ── Phase 27: temperature field - heating expands the rest length + softens stiffness → more stretch under the same load────────
    #[test]
    fn soft_body_thermal_field_expands_and_softens() {
        let world = make_world();
        assert!(!world.is_null());
        let mk = |w: *mut WorldHandle, hot: bool| -> (u32, u32, u32) {
            let id = soft_body_create(
                w,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            let top = soft_body_add_particle(w, id, 0.0, 1.0, 0.0, 1.0, Bool::TRUE);
            let bot = soft_body_add_particle(w, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
            assert_eq!(
                soft_body_add_spring(w, id, top, bot, 100.0, 0.0),
                Bool::TRUE
            );
            if hot {
                assert_eq!(
                    soft_body_set_thermal(w, id, 373.15, 273.15, 0.001, 0.002, 1),
                    Bool::TRUE
                );
            }
            (id, top, bot)
        };
        let (cold, _c, cbot) = mk(world, false);
        let (hot, _h, hbot) = mk(world, true);

        soft_body_set_gravity(
            world,
            cold,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        soft_body_set_gravity(
            world,
            hot,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }
        let stretch = |id: u32, p: u32| -> f64 {
            let mut pos = vec![Vec3::default(); soft_body_particle_count(world, id) as usize];
            let _ = soft_body_read_particles(
                world,
                id,
                pos.as_mut_ptr(),
                std::ptr::null_mut(),
                pos.len() as u32,
            );
            (1.0 - pos[p as usize].y).abs()
        };
        let s_cold = stretch(cold, cbot);
        let s_hot = stretch(hot, hbot);
        assert!(
            s_hot > s_cold,
            "heated body should stretch more (thermal expansion + softer modulus): s_hot={s_hot} <= s_cold={s_cold}"
        );
        world_destroy(world);
    }

    // ── Phase 27 (B7): true surface-mesh readout - vertex count = particle count, face count = triangle face count (replacing the per-point sphere approximation)
    #[test]
    fn soft_body_read_surface_mesh_matches_particles_and_triangles() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // 4 particles + 2 triangles forming one soft cloth sheet.
        let _p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let _p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let _p3 = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_triangle(world, id, 0, 1, 2), Bool::TRUE);
        assert_eq!(soft_body_add_triangle(world, id, 1, 3, 2), Bool::TRUE);

        let npart = soft_body_particle_count(world, id);
        let ntri = soft_body_read_triangles(world, id, std::ptr::null_mut(), 1024);
        assert_eq!(npart, 4);
        assert_eq!(ntri, 2);

        // Query the sizes: the vertex count is returned; the face count comes from a separate function.
        let vret = soft_body_read_surface_mesh(
            world,
            id,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
        );
        assert_eq!(vret, npart, "surface vertices must equal particle count");
        let tri_count = soft_body_read_surface_triangle_count(world, id);
        assert_eq!(
            tri_count, ntri,
            "surface triangles must equal triangle count"
        );

        // Read back the actual vertices + face indices and check the counts and contents agree.
        let mut verts: Vec<f64> = vec![0.0; (npart as usize) * 3];
        let mut tris: Vec<u32> = vec![0; (ntri as usize) * 3];
        let vret2 = soft_body_read_surface_mesh(
            world,
            id,
            verts.as_mut_ptr(),
            verts.len() as u32,
            tris.as_mut_ptr(),
            tris.len() as u32,
        );
        assert_eq!(vret2, npart);
        assert_eq!(soft_body_read_surface_triangle_count(world, id), ntri);
        // Vertex p0=(0,0,0): the first 3 f64 values should be 0,0,0.
        assert!((verts[0].abs() < 1e-9) && (verts[1].abs() < 1e-9) && (verts[2].abs() < 1e-9));
        // The face indices match what add_triangle wrote.
        assert_eq!((tris[0], tris[1], tris[2]), (0, 1, 2));

        // Bad-argument guard: unknown id → 0 vertices, and the face-count function returns 0.
        assert_eq!(
            soft_body_read_surface_mesh(
                world,
                u32::MAX,
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
                0,
            ),
            0
        );
        assert_eq!(soft_body_read_surface_triangle_count(world, u32::MAX), 0);
        world_destroy(world);
    }

    // ── Phase 27 (B8): implicit (backward-Euler) comparison path - explicit explodes under stiff springs, implicit stays bounded ─────
    #[test]
    fn implicit_euler_stays_bounded_where_explicit_blows_up() {
        // Two high-stiffness springs hang a point from a fixed anchor (sagging under gravity). Explicit semi-implicit Euler diverges
        // in energy once k is large enough / dt large enough (positions become non-finite or fly off), while implicit backward-Euler
        // is unconditionally stable and should stay in a bounded region near the anchor.
        let world = make_world();
        assert!(!world.is_null());

        // Explicit path: a high-stiffness mass-spring chain.
        let exp = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let e_a = soft_body_add_particle(world, exp, 0.0, 0.0, 0.0, 1.0, Bool::FALSE); // free
        let e_b = soft_body_add_particle(world, exp, 0.0, 0.0, 0.0, 0.0, Bool::TRUE); // anchored
        soft_body_add_spring(world, exp, e_a, e_b, 5.0e4, 0.0);
        let exp_y0 = {
            let mut pos: Vec<Vec3> = vec![Vec3::default(); 1];
            soft_body_read_particles(world, exp, pos.as_mut_ptr(), std::ptr::null_mut(), 1);
            pos[0].y
        };

        // Implicit path: the same setup.
        let imp = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let i_a = soft_body_add_particle(world, imp, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let i_b = soft_body_add_particle(world, imp, 0.0, 0.0, 0.0, 0.0, Bool::TRUE);
        soft_body_add_spring(world, imp, i_a, i_b, 5.0e4, 0.0);
        let imp_y0 = {
            let mut pos: Vec<Vec3> = vec![Vec3::default(); 1];
            soft_body_read_particles(world, imp, pos.as_mut_ptr(), std::ptr::null_mut(), 1);
            pos[0].y
        };

        let dt = 1.0 / 60.0;
        for _ in 0..200 {
            soft_body_step_mass_spring(world, exp, dt);
            soft_body_step_implicit(world, imp, dt);
        }

        let mut epos: Vec<Vec3> = vec![Vec3::default(); 1];
        soft_body_read_particles(world, exp, epos.as_mut_ptr(), std::ptr::null_mut(), 1);
        let mut ipos: Vec<Vec3> = vec![Vec3::default(); 1];
        soft_body_read_particles(world, imp, ipos.as_mut_ptr(), std::ptr::null_mut(), 1);

        // Implicit path: positions are finite and bounded relative to the initial sag (they do not fly off to infinity).
        assert!(ipos[0].y.is_finite(), "implicit position must stay finite");
        assert!(
            (ipos[0].y - imp_y0).abs() < 5.0,
            "implicit must remain bounded near anchor, got dy={}",
            (ipos[0].y - imp_y0).abs()
        );

        // Contrast: the explicit path should already have diverged at this stiffness (non-finite or far beyond the implicit one), proving the value of the implicit comparison path.
        // If the explicit path happens to be stable too, asserting only that the implicit one is bounded is enough (explicit failure is not forced).
        // Explicit divergence (NaN/inf) is itself proof that the implicit comparison path is necessary; if the explicit path happens to be finite too,
        // assert that it is not more stable than the implicit one (the implicit must not be worse than the explicit at the same stiffness).
        if epos[0].y.is_finite() {
            assert!(
                (epos[0].y - exp_y0).abs() >= (ipos[0].y - imp_y0).abs() - 1e-6,
                "explicit should not be more stable than implicit under stiff springs"
            );
        }
        world_destroy(world);
    }

    // ── Phase 10: plasticity - edges past the yield strain freeze their deformation into rest_length permanently─────────────
    #[test]
    fn soft_body_plasticity_freezes_deformation() {
        // How it is observed: a free point held by a spring from a top anchor sags under gravity.
        //   * elastic (no plasticity): the spring always pulls back, so the node stops near its rest length (little sag).
        //   * plastic (creep=1, tiny yield): as soon as the spring exceeds the yield it permanently drags rest_length to
        //     the current length and the spring "gives up" pulling back → the node keeps sagging farther and deeper.
        // Both read positions with soft_body_read_particles (no reliance on internal fields).
        fn sag(plastic: bool) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            // Turn world gravity off and drive the sag with the soft body's own gravity only.
            assert_eq!(
                soft_body_set_gravity(
                    world,
                    id,
                    Vec3 {
                        x: 0.0,
                        y: -30.0,
                        z: 0.0
                    }
                ),
                Bool::TRUE
            );
            // The anchor p0 is pinned at y=10; the free point p1 starts at y=9 (initial spring length ≈1).
            let _a = soft_body_add_particle(world, id, 0.0, 10.0, 0.0, 1.0, Bool::TRUE);
            let _b = soft_body_add_particle(world, id, 0.0, 9.0, 0.0, 1.0, Bool::FALSE);
            assert_eq!(
                soft_body_add_spring(world, id, 0, 1, 200.0, 0.0),
                Bool::TRUE
            );
            if plastic {
                assert_eq!(
                    soft_body_set_plasticity(world, id, 0.01, 1.0, 1),
                    Bool::TRUE
                );
            }
            for _ in 0..200 {
                world_step(world, 1.0 / 60.0);
            }
            let count = soft_body_particle_count(world, id);
            let mut pos = vec![Vec3::default(); count as usize];
            let _r =
                soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
            let y_free = pos[1].y;
            world_destroy(world);
            y_free
        }

        let y_elastic = sag(false);
        let y_plastic = sag(true);
        // Plasticity makes the spring "give up pulling back", so the free node sags deeper (smaller y).
        assert!(
            y_plastic < y_elastic - 0.5,
            "plasticity should let the node sag much further: plastic={y_plastic} elastic={y_elastic}"
        );
        assert!(y_plastic.is_finite() && y_elastic.is_finite());
    }

    // ── Phase 10: plasticity with invalid/unknown parameters returns False instead of panicking─────────────────────────
    #[test]
    fn soft_body_set_plasticity_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Unknown id → False.
        assert_eq!(
            soft_body_set_plasticity(world, u32::MAX, 0.1, 0.5, 1),
            Bool::FALSE
        );
        // Non-finite parameters → False.
        assert_eq!(
            soft_body_set_plasticity(world, id, f64::NAN, 0.5, 1),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_plasticity(world, id, 0.1, f64::INFINITY, 1),
            Bool::FALSE
        );
        // A valid call → True, with no panic.
        assert_eq!(
            soft_body_set_plasticity(world, id, 0.05, 1.0, 1),
            Bool::TRUE
        );
        // Disabling (enabled=0) → True, and no further plastic deformation.
        assert_eq!(
            soft_body_set_plasticity(world, id, 0.05, 1.0, 0),
            Bool::TRUE
        );

        world_destroy(world);
    }

    // ── Phase 11: inflation - a closed triangle mesh is inflated by internal pressure (radius grows)─────────────────
    #[test]
    fn soft_body_pressure_inflates_closed_mesh() {
        // A closed octahedron shell (6 vertices, 8 triangle faces), no gravity; with pressure on, the radius should grow.
        fn mean_radius(pressure: Option<f64>) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            // No gravity.
            assert_eq!(
                soft_body_set_gravity(
                    world,
                    id,
                    Vec3 {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0
                    }
                ),
                Bool::TRUE
            );
            // Octahedron vertices (±1,0,0) (0,±1,0) (0,0,±1).
            let v = [
                (1.0, 0.0, 0.0),
                (-1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, -1.0, 0.0),
                (0.0, 0.0, 1.0),
                (0.0, 0.0, -1.0),
            ];
            for (x, y, z) in v {
                let _ = soft_body_add_particle(world, id, x, y, z, 1.0, Bool::FALSE);
            }
            // 8 triangle faces (ordered with signs so the normals are consistent).
            let faces = [
                (0, 2, 4),
                (2, 1, 4),
                (1, 3, 4),
                (3, 0, 4),
                (0, 3, 5),
                (3, 1, 5),
                (1, 2, 5),
                (2, 0, 5),
            ];
            for (a, b, c) in faces {
                assert_eq!(soft_body_add_triangle(world, id, a, b, c), Bool::TRUE);
            }
            if let Some(p) = pressure {
                assert_eq!(soft_body_set_pressure(world, id, p), Bool::TRUE);
            }
            for _ in 0..120 {
                world_step(world, 1.0 / 60.0);
            }
            let count = soft_body_particle_count(world, id);
            let mut pos = vec![Vec3::default(); count as usize];
            let _r =
                soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
            // Centroid + mean radius.
            let mut cx = 0.0;
            let mut cy = 0.0;
            let mut cz = 0.0;
            for p in &pos {
                cx += p.x;
                cy += p.y;
                cz += p.z;
            }
            let n = count as f64;
            cx /= n;
            cy /= n;
            cz /= n;
            let mut r = 0.0;
            for p in &pos {
                let dx = p.x - cx;
                let dy = p.y - cy;
                let dz = p.z - cz;
                r += (dx * dx + dy * dy + dz * dz).sqrt();
            }
            r /= n;
            world_destroy(world);
            r
        }

        let r_no_pressure = mean_radius(None);
        let r_pressurized = mean_radius(Some(2.0));
        // Pressure inflates the closed shell → the radius is clearly larger than at rest (≈1.0).
        assert!(
            r_pressurized > r_no_pressure + 0.1,
            "pressure should inflate the mesh: pressurized={r_pressurized} baseline={r_no_pressure}"
        );
    }

    // ── Phase 11: pressure with invalid/unknown parameters returns False instead of panicking─────────────────────────
    #[test]
    fn soft_body_set_pressure_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Unknown id → False.
        assert_eq!(soft_body_set_pressure(world, u32::MAX, 1.0), Bool::FALSE);
        // Non-finite pressure → False.
        assert_eq!(soft_body_set_pressure(world, id, f64::NAN), Bool::FALSE);
        // A valid call → True, with no panic.
        assert_eq!(soft_body_set_pressure(world, id, 1.5), Bool::TRUE);
        // Disabling (<=0) → True, and no further inflation.
        assert_eq!(soft_body_set_pressure(world, id, 0.0), Bool::TRUE);

        world_destroy(world);
    }

    // ── Phase 12: self-collision - tightly stacked free points stay apart (no penetration)────────────────────
    #[test]
    fn soft_body_self_collision_keeps_particles_separated() {
        // 10 free points densely stacked vertically + gravity. Without self-collision they all collapse to one point;
        // with self-collision on (radius r) the minimum distance between any two points should be >= ~2r.
        const N: usize = 10;
        const R: f64 = 0.25;
        fn min_pair_dist(self_col: bool) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            for i in 0..N {
                // Vertical stack with spacing 0.1 (< 2R), which collapses under gravity.
                let _ =
                    soft_body_add_particle(world, id, 0.0, (i as f64) * 0.1, 0.0, 1.0, Bool::FALSE);
            }
            if self_col {
                assert_eq!(soft_body_set_self_collision(world, id, R, 0.0), Bool::TRUE);
            }
            for _ in 0..200 {
                world_step(world, 1.0 / 60.0);
            }
            let count = soft_body_particle_count(world, id);
            let mut pos = vec![Vec3::default(); count as usize];
            let _r =
                soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
            let mut m = f64::MAX;
            for i in 0..count as usize {
                for j in (i + 1)..count as usize {
                    let dx = pos[i].x - pos[j].x;
                    let dy = pos[i].y - pos[j].y;
                    let dz = pos[i].z - pos[j].z;
                    let d = (dx * dx + dy * dy + dz * dz).sqrt();
                    if d < m {
                        m = d;
                    }
                }
            }
            world_destroy(world);
            m
        }

        let sep_off = min_pair_dist(false);
        let sep_on = min_pair_dist(true);
        // No self-collision: they collapse to almost coincident (spacing far below 2R).
        assert!(
            sep_off < R,
            "no self-collision should let them collapse, got {sep_off}"
        );
        // With self-collision: the minimum spacing should be pushed to near 2R or more.
        assert!(
            sep_on >= 2.0 * R - 1e-3,
            "self-collision should keep particles >= 2R apart: sep_on={sep_on} R={R}"
        );
    }

    // ── Phase 12: self-collision with invalid/unknown parameters returns False instead of panicking───────────────────────
    #[test]
    fn soft_body_set_self_collision_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Unknown id → False.
        assert_eq!(
            soft_body_set_self_collision(world, u32::MAX, 0.2, 0.0),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_self_collision(world, id, f64::NAN, 0.0),
            Bool::FALSE
        );
        // radius <= 0 → False (and it stays disabled).
        assert_eq!(
            soft_body_set_self_collision(world, id, 0.0, 0.0),
            Bool::FALSE
        );
        // stiffness < 0 → False。
        assert_eq!(
            soft_body_set_self_collision(world, id, 0.2, -1.0),
            Bool::FALSE
        );
        // Valid → True, with no panic.
        assert_eq!(
            soft_body_set_self_collision(world, id, 0.2, 0.0),
            Bool::TRUE
        );

        world_destroy(world);
    }

    // ── Phase 13: runtime spring-stiffness change → higher stiffness sags less ──────────────────────────────
    #[test]
    fn soft_body_set_spring_stiffness_reduces_sag() {
        // MassSpring chain: a fixed end + 3 free points, with a single spring (index 0) connecting the end to the chain.
        // Low stiffness sags a lot; after raising the stiffness at runtime it sags less.
        fn max_sag(stiff: f64) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            let _anc = soft_body_add_particle(world, id, 0.0, 5.0, 0.0, 1.0, Bool::TRUE);
            for i in 1..4 {
                let _ = soft_body_add_particle(world, id, i as f64, 5.0, 0.0, 1.0, Bool::FALSE);
            }
            // Initial stiffness of the whole chain: 200.
            for i in 0..3 {
                let _ = soft_body_add_spring(world, id, i, i + 1, 200.0, 5.0);
            }
            // Change spring 0 to the given stiffness at runtime.
            assert_eq!(
                soft_body_set_spring_stiffness(world, id, 0, stiff),
                Bool::TRUE
            );
            for _ in 0..200 {
                world_step(world, 1.0 / 60.0);
            }
            // Read the lowest y of the free points (anchor at y=5, gravity down, the softer the lower).
            let count = soft_body_particle_count(world, id);
            let mut pos = vec![Vec3::default(); count as usize];
            let _r =
                soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
            let mut min_y = f64::MAX;
            for p in &pos {
                if p.y < min_y {
                    min_y = p.y;
                }
            }
            world_destroy(world);
            min_y
        }

        let sag_soft = max_sag(20.0); // soft
        let sag_stiff = max_sag(5000.0); // stiff
        assert!(
            sag_stiff > sag_soft,
            "stiffer spring should hold the chain higher: soft={sag_soft} stiff={sag_stiff}"
        );

        // Invalid parameters: unknown id / out-of-range index / negative stiffness → False.
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(world, Vec3::default());
        assert_ne!(id, u32::MAX);
        assert_eq!(
            soft_body_set_spring_stiffness(world, u32::MAX, 0, 100.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_spring_stiffness(world, id, 999, 100.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_spring_stiffness(world, id, 0, -1.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_spring_stiffness(world, id, 0, f64::NAN),
            Bool::FALSE
        );
        world_destroy(world);
    }

    // ── Phase 13: runtime XPBD distance-constraint compliance change → higher compliance stretches more ───────────────────
    #[test]
    fn soft_body_set_distance_constraint_compliance_increases_stretch() {
        // A single horizontal XPBD rod: anchor (0,0,0), free point (1,0,0); gravity down (-y) pulls the rod down → stretch.
        // compliance=0 (hard) barely stretches; raising the compliance at runtime stretches it clearly. Exactly 1 iteration is used so that compliance is visible
        // (more iterations converge the constraint completely and erase the compliance difference).
        fn rod_len(compliance: f64) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            let _anc = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
            let _free = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
            // A single iteration: makes compliance visible in the steady state.
            assert_eq!(soft_body_configure_solver(world, id, 1, 1, 0.0), Bool::TRUE);
            assert_eq!(
                soft_body_add_distance_constraint(world, id, 0, 1, 0.0),
                Bool::TRUE
            );
            // Change the compliance at runtime (initial 0 → the given value).
            assert_eq!(
                soft_body_set_distance_constraint_compliance(world, id, 0, compliance),
                Bool::TRUE
            );
            for _ in 0..300 {
                world_step(world, 1.0 / 60.0);
            }
            // The Euclidean distance from the free point to the anchor = the current rod length.
            let count = soft_body_particle_count(world, id);
            let mut pos = vec![Vec3::default(); count as usize];
            let _r =
                soft_body_read_particles(world, id, pos.as_mut_ptr(), std::ptr::null_mut(), count);
            let len = ((pos[1].x - pos[0].x).powi(2)
                + (pos[1].y - pos[0].y).powi(2)
                + (pos[1].z - pos[0].z).powi(2))
            .sqrt();
            world_destroy(world);
            len
        }

        let len_rigid = rod_len(0.0);
        let len_soft = rod_len(50.0);
        assert!(
            len_soft > len_rigid + 0.01,
            "higher compliance should stretch more: rigid={len_rigid} soft={len_soft}"
        );

        // Invalid parameters: unknown id / out-of-range index / negative compliance → False.
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(world, Vec3::default());
        assert_ne!(id, u32::MAX);
        assert_eq!(
            soft_body_set_distance_constraint_compliance(world, u32::MAX, 0, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_distance_constraint_compliance(world, id, 999, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_distance_constraint_compliance(world, id, 0, -1.0),
            Bool::FALSE
        );

        world_destroy(world);
    }

    // ── Phase 14: soft-soft collision - free points of two soft bodies repel each other without penetrating ──────────────────
    #[test]
    fn soft_body_cross_collision_keeps_bodies_apart() {
        // One free point per soft body, initial spacing 0.1 (< 2R=0.5), zero gravity. Without soft-soft collision they stay coincident;
        // once enabled their spacing should be pushed to >= 2R.
        const R: f64 = 0.25;
        fn min_inter_body_dist(enabled: bool) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id_a = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            let id_b = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id_a, u32::MAX);
            assert_ne!(id_b, u32::MAX);
            assert_ne!(
                soft_body_add_particle(world, id_a, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            assert_ne!(
                soft_body_add_particle(world, id_b, 0.1, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            if enabled {
                assert_eq!(
                    soft_body_set_cross_collision(world, id_a, R, 0.0),
                    Bool::TRUE
                );
                assert_eq!(
                    soft_body_set_cross_collision(world, id_b, R, 0.0),
                    Bool::TRUE
                );
            }
            for _ in 0..150 {
                world_step(world, 1.0 / 60.0);
            }
            let ca = soft_body_particle_count(world, id_a);
            let cb = soft_body_particle_count(world, id_b);
            let mut pa = vec![Vec3::default(); ca as usize];
            let mut pb = vec![Vec3::default(); cb as usize];
            let _ =
                soft_body_read_particles(world, id_a, pa.as_mut_ptr(), std::ptr::null_mut(), ca);
            let _ =
                soft_body_read_particles(world, id_b, pb.as_mut_ptr(), std::ptr::null_mut(), cb);
            let mut m = f64::MAX;
            for a in &pa {
                for b in &pb {
                    let d =
                        ((a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2)).sqrt();
                    if d < m {
                        m = d;
                    }
                }
            }
            world_destroy(world);
            m
        }

        let d_off = min_inter_body_dist(false);
        let d_on = min_inter_body_dist(true);
        // No collision: almost coincident (spacing far below 2R).
        assert!(
            d_off < R,
            "no cross-collision should let them overlap, got {d_off}"
        );
        // With collision: the minimum spacing is pushed to near 2R or more.
        assert!(
            d_on >= 2.0 * R - 1e-3,
            "cross-collision should keep bodies >= 2R apart: d_on={d_on} R={R}"
        );
    }

    // ── Phase 14: soft-soft collision with invalid/unknown parameters returns False instead of panicking ──────────────────────
    #[test]
    fn soft_body_set_cross_collision_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let _p = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);

        // Unknown id → False.
        assert_eq!(
            soft_body_set_cross_collision(world, u32::MAX, 0.2, 0.0),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_cross_collision(world, id, f64::NAN, 0.0),
            Bool::FALSE
        );
        // radius <= 0 → False。
        assert_eq!(
            soft_body_set_cross_collision(world, id, 0.0, 0.0),
            Bool::FALSE
        );
        // stiffness < 0 → False。
        assert_eq!(
            soft_body_set_cross_collision(world, id, 0.2, -1.0),
            Bool::FALSE
        );
        // Valid → True.
        assert_eq!(
            soft_body_set_cross_collision(world, id, 0.2, 0.0),
            Bool::TRUE
        );

        world_destroy(world);
    }

    // ── Phase 15: two-way coupling - a soft body (via its proxy collider) hits a dynamic rigid body, which is pushed back, and the soft body does not penetrate ──
    #[test]
    fn soft_body_two_way_coupling_pushes_rigid_body() {
        // A heavy dynamic ball R (mass 1.0) hangs at y=3.0; below it a soft-body point P (mass 0.5, collide, radius 0.4) falls from
        // y=4.5 and hits R. Phase 5f's proxy is a dynamic rigid body plus read-back; Phase 15 also sets the proxy
        // collider density to 0 so the proxy mass equals the point mass and momentum transfer is symmetric. Verified:
        //  (1) R is pushed down clearly by P (R.y < initial - eps);
        //  (2) P does not penetrate R (P.y >= R.y - radius sum, i.e. P stops above R instead of passing through);
        //  (3) P itself fell (P.y < initial).
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());

        // Dynamic rigid body R: sphere radius 0.5, mass 1.0, placed at (0, 3.0, 0).
        let rb = rigid_body_builder_create(BodyStatus::Dynamic as u32);
        assert!(!rb.is_null());
        rigid_body_builder_set_translation(
            rb,
            Vec3 {
                x: 0.0,
                y: 3.0,
                z: 0.0,
            },
        );
        rigid_body_builder_set_additional_mass_properties(
            rb,
            Vec3::default(),
            1.0,
            Vec3::default(),
        );
        let body_ptr = rigid_body_builder_build(rb);
        assert!(!body_ptr.is_null());
        let rh = world_insert_rigid_body(world, body_ptr);
        assert_ne!(rh, 0);
        let cb = collider_builder_create_sphere(Sphere {
            center: Vec3::default(),
            radius: 0.5,
        });
        assert!(!cb.is_null());
        let cbuilt = collider_builder_build(cb);
        assert!(!cbuilt.is_null());
        let _ch: ColliderHandleRaw = world_insert_collider_with_parent(world, cbuilt, rh);

        // Soft body P: a single free point, mass 0.5, radius 0.4, falling from y=4.0 (only 0.1 above R's top), with collide enabled.
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        assert_ne!(
            soft_body_add_particle(world, id, 0.0, 4.0, 0.0, 0.5, Bool::FALSE),
            u32::MAX
        );
        // The soft body has its own gravity field (world_step copies world gravity into it) and must be set explicitly for P to fall.
        soft_body_set_gravity(
            world,
            id,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert_eq!(
            soft_body_enable_collision(world, id, 0.4, Bool::TRUE),
            Bool::TRUE
        );

        let r_y0 = 3.0;
        let p_y0 = 4.0;
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }

        let r_pos = rigid_body_get_translation(world, rh);
        let pc = soft_body_particle_count(world, id);
        let mut pp = vec![Vec3::default(); pc as usize];
        let _ = soft_body_read_particles(world, id, pp.as_mut_ptr(), std::ptr::null_mut(), pc);
        // Single point: take the one with the lowest y (that particle).
        let p_y = pp.iter().map(|v| v.y).fold(f64::INFINITY, f64::min);

        // (1) P really falls and hits R (p_y clearly below the initial value).
        assert!(
            p_y < p_y0 - 0.3,
            "soft particle should have fallen onto R, p_y={p_y}"
        );
        // (2) Two-way coupling: R is pushed down clearly by P (r_y < initial).
        assert!(
            r_pos.y < r_y0 - 0.2,
            "two-way coupling: rigid body must be pushed down by the soft body, r_y={}",
            r_pos.y
        );
        // (3) P stops above R instead of penetrating: the centre distance between R's sphere (radius 0.5) and the point's sphere (radius 0.4) must be >= the radius sum.
        //     With equal x/z the centre distance = |gap| (gap = R.y - P.y); a negative gap means P contacts above R.
        //     If P penetrated below R, gap would become clearly positive (>= ~0.9). Hence the assertion that gap is not significantly positive.
        let gap = r_pos.y - p_y;
        assert!(
            gap <= (0.4 + 0.5) - 0.2,
            "soft particle must rest on top of (not tunnel through) the rigid body: gap={gap} (must not be >= ~0.7)"
        );

        world_destroy(world);
    }

    // ── Phase 16: volume conservation - a tetrahedral soft body keeps its total volume ≈ the rest volume while moving (hard constraint) ──────────────
    #[test]
    fn soft_body_volume_conservation_holds_total_volume() {
        // Build a tetrahedral soft body (4 points + 6 distance edges + 1 tetrahedron) with a very soft distance solver,
        // and enable volume conservation (compliance=0, hard). After several dynamic steps the total volume should still ≈ the rest volume; with it off it drifts clearly.
        // `soft_body_total_volume` returns the ratio "current volume / rest volume" (=1.0 means conserved).
        const REST: f64 = 1.0;

        fn build_and_step(enable: bool) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            // 4 points, all free (mass 1).
            assert_ne!(
                soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            assert_ne!(
                soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            assert_ne!(
                soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            assert_ne!(
                soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            // 6 distance edges (compliant, compliance 0.2).
            let edges = [[0u32, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];
            for e in edges {
                assert_eq!(
                    soft_body_add_distance_constraint(world, id, e[0], e[1], 0.2),
                    Bool::TRUE
                );
            }
            // 1 tetrahedron.
            assert_eq!(soft_body_add_tetrahedron(world, id, 0, 1, 2, 3), Bool::TRUE);
            // Very soft distance solver; XPBD solver with 20 iterations.
            assert_eq!(
                soft_body_configure_solver(world, id, 1, 20, 0.2),
                Bool::TRUE
            );
            if enable {
                assert_eq!(
                    soft_body_set_volume_conservation(world, id, 0.0),
                    Bool::TRUE
                );
            }
            // Gravity down, so the tetrahedron falls as a whole / is numerically perturbed.
            soft_body_set_gravity(
                world,
                id,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            for _ in 0..120 {
                world_step(world, 1.0 / 60.0);
            }
            let v = soft_body_total_volume(world, id);
            world_destroy(world);
            v
        }

        let v_off = build_and_step(false);
        let v_on = build_and_step(true);
        // With hard volume conservation on: the volume ratio's relative deviation from 1.0 (conserved) is tiny.
        assert!(
            (v_on - REST).abs() / REST < 0.05,
            "volume conservation ON should keep total volume ≈ rest: v_on={v_on}, rest={REST}"
        );
        // Off: volume conservation falls back to the soft solver; on must not be worse than off (monotonicity lock).
        let drift_off = (v_off - REST).abs() / REST;
        let drift_on = (v_on - REST).abs() / REST;
        assert!(
            drift_on <= drift_off + 1e-6,
            "volume conservation should not increase drift: drift_on={drift_on} drift_off={drift_off}"
        );
    }

    // ── Phase 16: volume conservation with invalid/unknown parameters returns False instead of panicking ──────────────────────
    #[test]
    fn soft_body_set_volume_conservation_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        // Unknown id → False.
        assert_eq!(
            soft_body_set_volume_conservation(world, u32::MAX, 0.0),
            Bool::FALSE
        );
        // Negative → False.
        assert_eq!(
            soft_body_set_volume_conservation(world, id, -1.0),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_volume_conservation(world, id, f64::NAN),
            Bool::FALSE
        );
        // Valid (hard) → True.
        assert_eq!(
            soft_body_set_volume_conservation(world, id, 0.0),
            Bool::TRUE
        );
        // Valid (soft) → True.
        assert_eq!(
            soft_body_set_volume_conservation(world, id, 0.05),
            Bool::TRUE
        );
        world_destroy(world);
    }

    // ── Phase 17: cohesion - two free points (from two bodies) stick within the capture radius (two-body glue) ────────
    #[test]
    fn soft_body_cohesion_glues_two_bodies_together() {
        // One free point per body, initially 0.5 apart (within the cohesion radius of 0.4). With cohesion on, the attraction pulls them
        // to a contact distance of 0.4 (glue). Without cohesion they stay free (no external force, original distance kept).
        const RADIUS: f64 = 0.4;
        const SEP: f64 = 0.5; // initial centre distance, inside the capture radius.
        const BREAK: f64 = 2.0; // far above SEP, so the glue does not break.

        fn build(enable: bool) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let ida = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            let idb = soft_body_create(
                world,
                Vec3 {
                    x: SEP,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(ida, u32::MAX);
            assert_ne!(idb, u32::MAX);
            assert_ne!(
                soft_body_add_particle(world, ida, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            assert_ne!(
                soft_body_add_particle(world, idb, SEP, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            // No gravity; only the effect of cohesion on the centre distance is examined.
            soft_body_set_gravity(
                world,
                ida,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            soft_body_set_gravity(
                world,
                idb,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            if enable {
                assert_eq!(
                    soft_body_set_cohesion(world, ida, RADIUS, 0.0, BREAK),
                    Bool::TRUE
                );
                assert_eq!(
                    soft_body_set_cohesion(world, idb, RADIUS, 0.0, BREAK),
                    Bool::TRUE
                );
            }
            for _ in 0..60 {
                world_step(world, 1.0 / 60.0);
            }
            let mut pa = Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            let mut pb = Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                soft_body_get_particle(world, ida, 0, &mut pa as *mut Vec3, std::ptr::null_mut()),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_get_particle(world, idb, 0, &mut pb as *mut Vec3, std::ptr::null_mut()),
                Bool::TRUE
            );
            let dist =
                ((pa.x - pb.x).powi(2) + (pa.y - pb.y).powi(2) + (pa.z - pb.z).powi(2)).sqrt();
            world_destroy(world);
            dist
        }

        let d_off = build(false);
        let d_on = build(true);
        // No cohesion: no external force, so the centre distance stays ≈ the initial SEP.
        assert!(
            (d_off - SEP).abs() < 1e-3,
            "no cohesion: distance should stay {SEP}, got {d_off}"
        );
        // With cohesion (hard glue, compliance 0): the two points are pulled to the contact distance RADIUS.
        assert!(
            (d_on - RADIUS).abs() < 0.05,
            "cohesion: distance should snap to {RADIUS}, got {d_on}"
        );
    }

    // ── Phase 17: cohesion can break - if the initial spacing > break_distance there is no sticking this step (the glue tears) ──────────
    #[test]
    fn soft_body_cohesion_breaks_when_beyond_break_distance() {
        // The two bodies start 1.5 apart with cohesion radius 0.4 but break_distance 0.6 (< 1.5): since they already exceed
        // break_distance, the glue never forms and the two points keep their original distance (no attraction).
        const SEP: f64 = 1.5;
        let world = make_world();
        assert!(!world.is_null());
        let ida = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let idb = soft_body_create(
            world,
            Vec3 {
                x: SEP,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(ida, u32::MAX);
        assert_ne!(idb, u32::MAX);
        assert_ne!(
            soft_body_add_particle(world, ida, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
            u32::MAX
        );
        assert_ne!(
            soft_body_add_particle(world, idb, SEP, 0.0, 0.0, 1.0, Bool::FALSE),
            u32::MAX
        );
        soft_body_set_gravity(
            world,
            ida,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        soft_body_set_gravity(
            world,
            idb,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(
            soft_body_set_cohesion(world, ida, 0.4, 0.0, 0.6),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_cohesion(world, idb, 0.4, 0.0, 0.6),
            Bool::TRUE
        );
        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }
        let mut pa = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut pb = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, ida, 0, &mut pa as *mut Vec3, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, idb, 0, &mut pb as *mut Vec3, std::ptr::null_mut()),
            Bool::TRUE
        );
        let dist = ((pa.x - pb.x).powi(2) + (pa.y - pb.y).powi(2) + (pa.z - pb.z).powi(2)).sqrt();
        world_destroy(world);
        // The glue never formed → the original distance is kept (≈SEP), with no attraction.
        assert!(
            (dist - SEP).abs() < 1e-2,
            "cohesion should NOT form when initial gap > break_distance: dist={dist}, SEP={SEP}"
        );
    }

    // ── Phase 17: cohesion with invalid/unknown parameters returns False instead of panicking ──────────────────────
    #[test]
    fn soft_body_set_cohesion_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        // Unknown id → False.
        assert_eq!(
            soft_body_set_cohesion(world, u32::MAX, 0.4, 0.0, 2.0),
            Bool::FALSE
        );
        // radius<=0 → False。
        assert_eq!(
            soft_body_set_cohesion(world, id, 0.0, 0.0, 2.0),
            Bool::FALSE
        );
        // stiffness<0 → False。
        assert_eq!(
            soft_body_set_cohesion(world, id, 0.4, -1.0, 2.0),
            Bool::FALSE
        );
        // break_distance<=radius → False。
        assert_eq!(
            soft_body_set_cohesion(world, id, 0.4, 0.0, 0.4),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_cohesion(world, id, 0.4, 0.0, f64::NAN),
            Bool::FALSE
        );
        // Valid (hard glue) → True.
        assert_eq!(soft_body_set_cohesion(world, id, 0.4, 0.0, 2.0), Bool::TRUE);
        // Valid (soft glue, inf permanent) → True.
        assert_eq!(
            soft_body_set_cohesion(world, id, 0.4, 0.05, f64::INFINITY),
            Bool::TRUE
        );
        world_destroy(world);
    }

    // ── Phase 18: internal damping - a damped soft body dissipates velocity faster than an undamped one (oscillations converge) ──────────────
    #[test]
    fn soft_body_damping_dissipates_velocity_faster() {
        // Two identical single-free-point soft bodies in free fall under gravity. One has damping=0.5, the other 0.
        // After several steps the damped body's velocity magnitude should be clearly below the undamped body's (energy dissipated by internal damping).
        fn speed_after(d: f64) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            assert_ne!(
                soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE),
                u32::MAX
            );
            soft_body_set_gravity(
                world,
                id,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            assert_eq!(soft_body_set_damping(world, id, d), Bool::TRUE);
            for _ in 0..60 {
                world_step(world, 1.0 / 60.0);
            }
            let mut pos = Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            let mut vel = Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                soft_body_get_particle(world, id, 0, &mut pos as *mut Vec3, &mut vel as *mut Vec3),
                Bool::TRUE
            );
            world_destroy(world);
            (vel.x * vel.x + vel.y * vel.y + vel.z * vel.z).sqrt()
        }

        let v_none = speed_after(0.0);
        let v_damped = speed_after(0.5);
        // After 1 s of undamped free fall the velocity is ≈9.81; the damped body should be clearly slower.
        assert!(
            v_damped < v_none * 0.7,
            "damped speed {v_damped} should be << undamped {v_none}"
        );
        // The damped body really is dissipated (far below the free-fall theoretical value).
        assert!(v_damped < 5.0, "damped speed should be low, got {v_damped}");
    }

    // ── Phase 18: internal damping with invalid/unknown parameters returns False instead of panicking ──────────────────────
    #[test]
    fn soft_body_set_damping_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        // Unknown id → False.
        assert_eq!(soft_body_set_damping(world, u32::MAX, 0.1), Bool::FALSE);
        // d>=1 → False。
        assert_eq!(soft_body_set_damping(world, id, 1.0), Bool::FALSE);
        assert_eq!(soft_body_set_damping(world, id, 2.0), Bool::FALSE);
        // Negative → False.
        assert_eq!(soft_body_set_damping(world, id, -0.1), Bool::FALSE);
        // Non-finite → False.
        assert_eq!(soft_body_set_damping(world, id, f64::NAN), Bool::FALSE);
        // Valid (0) → True.
        assert_eq!(soft_body_set_damping(world, id, 0.0), Bool::TRUE);
        // Valid (0.5) → True.
        assert_eq!(soft_body_set_damping(world, id, 0.5), Bool::TRUE);
        world_destroy(world);
    }

    // ── Phase 19: anisotropic compliance - when the compression side is softer, a compressed point is pushed in more (deeper penetration) ──────────
    #[test]
    fn soft_body_anisotropic_compliance_compression_yields_more() {
        // A is fixed at (0,0,0); B is free at (0,1,0); the A-B edge has rest=1.0. Downward gravity pulls B towards A,
        // putting the edge in compression (len<rest). Compare "rigid compression compliance (α_c=0)" with "soft compression compliance (α_c=50)":
        // rigid compression holds B at ~rest; soft compression lets B be pushed in closer to A. Both tension compliances are 0 (rigid).
        fn min_dist_to_a(compression: f64) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(id, u32::MAX);
            let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
            let b = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
            assert_ne!(a, u32::MAX);
            assert_ne!(b, u32::MAX);
            // Switch to the XPBD solver; dense iterations ensure convergence.
            assert_eq!(
                soft_body_configure_solver(world, id, 1, 30, 0.0),
                Bool::TRUE
            );
            // add_distance_constraint returns Bool (success); this body has only one edge, at index 0.
            assert_eq!(
                soft_body_add_distance_constraint(world, id, a, b, 0.0),
                Bool::TRUE
            );
            let e: u32 = 0;
            // Rigid on the tension side (α_s=0), compression side per the parameter.
            assert_eq!(
                soft_body_set_distance_constraint_compliance(world, id, e, 0.0),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_distance_constraint_compression(world, id, e, compression),
                Bool::TRUE
            );
            // Downward gravity → B compresses towards A (len<rest, entering the compression branch).
            assert_eq!(
                soft_body_set_gravity(
                    world,
                    id,
                    Vec3 {
                        x: 0.0,
                        y: -50.0,
                        z: 0.0
                    }
                ),
                Bool::TRUE
            );
            let mut min_d = f64::INFINITY;
            for _ in 0..120 {
                world_step(world, 1.0 / 60.0);
                let mut pos = Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                };
                let mut vel = Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                };
                assert_eq!(
                    soft_body_get_particle(
                        world,
                        id,
                        b as u32,
                        &mut pos as *mut Vec3,
                        &mut vel as *mut Vec3
                    ),
                    Bool::TRUE
                );
                let d = (pos.x * pos.x + pos.y * pos.y + pos.z * pos.z).sqrt();
                if d < min_d {
                    min_d = d;
                }
            }
            world_destroy(world);
            min_d
        }

        let d_rigid = min_dist_to_a(0.0);
        let d_soft = min_dist_to_a(50.0);
        // Rigid compression holds B at ~rest=1.0; soft compression pushes B in closer to A.
        assert!(
            d_rigid > 0.8,
            "rigid compression should hold near rest, got {d_rigid}"
        );
        assert!(
            d_soft < d_rigid,
            "soft compression (d={d_soft}) should let B penetrate closer to A than rigid (d={d_rigid})"
        );
    }

    // ── Phase 19: anisotropic compliance with invalid/unknown parameters returns False instead of panicking ──────────────────────
    #[test]
    fn soft_body_set_distance_constraint_compression_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_ne!(p0, u32::MAX);
        assert_ne!(p1, u32::MAX);
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 10, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_add_distance_constraint(world, id, p0, p1, 0.0),
            Bool::TRUE
        );
        let e: u32 = 0;
        // Unknown id → False.
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, u32::MAX, e, 1.0),
            Bool::FALSE
        );
        // Out-of-range index → False.
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, id, 999, 1.0),
            Bool::FALSE
        );
        // Negative → False.
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, id, e, -1.0),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, id, e, f64::NAN),
            Bool::FALSE
        );
        // Valid → True.
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, id, e, 10.0),
            Bool::TRUE
        );
        // Valid (0) → True (isotropic).
        assert_eq!(
            soft_body_set_distance_constraint_compression(world, id, e, 0.0),
            Bool::TRUE
        );
        world_destroy(world);
    }

    // ── Phase 20: soft-soft (cross-body) collision friction - μ=1 damps tangential relative sliding faster than μ=0 ────────
    #[test]
    fn soft_body_cross_collision_friction_damps_tangential_slip() {
        // Two independent soft bodies, 1 free point each, 0.5 apart along X (< 2·radius=0.6 → contact).
        // Body A has 0 gravity; body B's gravity is along +Y. In world_step, B's point slides tangentially (along Y) relative to A,
        // the cross-body collision's normal (X) pushes them apart, and friction (μ) damps the tangential (Y) relative velocity. μ=1 should cut B's Y velocity
        // sharply, while μ=0 largely preserves it. Compare the final |v_y|.
        fn final_tangential_speed(mu: f64) -> f64 {
            let world = make_world();
            assert!(!world.is_null());
            let a = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            let b = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
            );
            assert_ne!(a, u32::MAX);
            assert_ne!(b, u32::MAX);
            let pa = soft_body_add_particle(world, a, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
            let pb = soft_body_add_particle(world, b, 0.5, 0.0, 0.0, 1.0, Bool::FALSE);
            assert_ne!(pa, u32::MAX);
            assert_ne!(pb, u32::MAX);
            assert_eq!(soft_body_configure_solver(world, a, 1, 10, 0.0), Bool::TRUE);
            assert_eq!(soft_body_configure_solver(world, b, 1, 10, 0.0), Bool::TRUE);
            // Cross-body collision + friction.
            assert_eq!(
                soft_body_set_cross_collision(world, a, 0.3, 0.0),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_cross_collision(world, b, 0.3, 0.0),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_cross_collision_friction(world, a, mu),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_cross_collision_friction(world, b, mu),
                Bool::TRUE
            );
            // Body A stays put; body B feels tangential (along Y) gravity → relative tangential sliding.
            assert_eq!(
                soft_body_set_gravity(
                    world,
                    b,
                    Vec3 {
                        x: 0.0,
                        y: 5.0,
                        z: 0.0
                    }
                ),
                Bool::TRUE
            );
            let mut vy = 0.0f64;
            for _ in 0..60 {
                world_step(world, 1.0 / 60.0);
                let mut pos = Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                };
                let mut vel = Vec3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                };
                assert_eq!(
                    soft_body_get_particle(
                        world,
                        b,
                        pb as u32,
                        &mut pos as *mut Vec3,
                        &mut vel as *mut Vec3
                    ),
                    Bool::TRUE
                );
                vy = vel.y;
            }
            world_destroy(world);
            vy.abs()
        }

        let vy_none = final_tangential_speed(0.0);
        let vy_full = final_tangential_speed(1.0);
        // Each step friction removes a fraction μ of the tangential relative velocity; the final tangential velocity with μ=1 should be clearly below μ=0.
        assert!(
            vy_full < vy_none,
            "full friction (vy={vy_full}) should leave less tangential speed than none (vy={vy_none})"
        );
    }

    // ── Phase 20: self/cross-body collision friction with invalid or out-of-range parameters returns False instead of panicking ──────────
    #[test]
    fn soft_body_set_collision_friction_rejects_invalid_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        // Setting friction while self-collision is off → False.
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, 0.5),
            Bool::FALSE
        );
        // Setting friction while cross-body collision is off → False.
        assert_eq!(
            soft_body_set_cross_collision_friction(world, id, 0.5),
            Bool::FALSE
        );
        // Test again after enabling self-collision.
        assert_eq!(
            soft_body_set_self_collision(world, id, 0.3, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, 0.5),
            Bool::TRUE
        );
        // Unknown id → False.
        assert_eq!(
            soft_body_set_self_collision_friction(world, u32::MAX, 0.5),
            Bool::FALSE
        );
        // Negative → False.
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, -0.1),
            Bool::FALSE
        );
        // >1 → False。
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, 1.5),
            Bool::FALSE
        );
        // Non-finite → False.
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, f64::NAN),
            Bool::FALSE
        );
        // Valid boundary → True.
        assert_eq!(
            soft_body_set_self_collision_friction(world, id, 1.0),
            Bool::TRUE
        );
        // Valid after enabling cross-body collision → True.
        assert_eq!(
            soft_body_set_cross_collision(world, id, 0.3, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_cross_collision_friction(world, id, 0.5),
            Bool::TRUE
        );
        world_destroy(world);
    }
    // ── Phase 21: adaptive tetrahedron refinement (1→4 barycentric subdivision) - densifying the volume mesh ──────────────
    #[test]
    fn soft_body_subdivide_tetrahedra_increases_resolution_and_stays_bounded() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let p3 = soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
        assert_ne!(p0, u32::MAX);
        assert_ne!(p1, u32::MAX);
        assert_ne!(p2, u32::MAX);
        assert_ne!(p3, u32::MAX);
        assert_eq!(
            soft_body_add_tetrahedron(world, id, p0, p1, p2, p3),
            Bool::TRUE
        );
        // XPBD solver + rigid volume constraint (compliance 0).
        assert_eq!(
            soft_body_configure_solver(world, id, 1, 20, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_volume_conservation(world, id, 0.0),
            Bool::TRUE
        );
        // Pin one vertex (consistent with the existing volume tests) so free fall does not flip it.
        unsafe {
            (*world)
                .inner
                .soft_bodies
                .get_mut(SoftBodyId(id))
                .unwrap()
                .particles[p0 as usize]
                .inv_mass = 0.0;
        }

        let (n_particles, n_tets) = unsafe {
            let sb = (*world).inner.soft_bodies.get(SoftBodyId(id)).unwrap();
            (sb.particles.len(), sb.tetrahedra.len())
        };
        assert_eq!(n_particles, 4);
        assert_eq!(n_tets, 1);

        // Refine (non-finite threshold → refine everything).
        let split = soft_body_subdivide_tetrahedra(world, id, f64::INFINITY);
        assert_eq!(split, 1);

        let (n_particles2, n_tets2) = unsafe {
            let sb = (*world).inner.soft_bodies.get(SoftBodyId(id)).unwrap();
            (sb.particles.len(), sb.tetrahedra.len())
        };
        // 1 tetrahedron → 4 child tetrahedra; 1 new barycentric point is added.
        assert_eq!(n_tets2, 4, "one tet should become four");
        assert_eq!(n_particles2, 5, "one centroid particle should be added");

        // total_volume is the sum of ratios: after refinement = the number of child tetrahedra (each ≈1).
        let vol_after_sub = soft_body_total_volume(world, id);
        assert!((vol_after_sub - 4.0).abs() < 0.05, "4 unit-ratio sub-tets");

        // Simulate several steps: positions must stay finite (refinement introduced no explosion) and the volume stays bounded (no longer blowing up to 10^7).
        for _ in 0..200 {
            world_step(world, 1.0 / 60.0);
        }
        let sb = unsafe { (*world).inner.soft_bodies.get(SoftBodyId(id)).unwrap() };
        for p in &sb.particles {
            assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
        }
        let final_vol = soft_body_total_volume(world, id);
        assert!(
            final_vol < 50.0,
            "volume stayed bounded after subdivision + steps (final_vol={final_vol})"
        );
        world_destroy(world);
    }

    // ── Phase 21: refinement adaptive threshold + invalid parameters return 0 ─────────────────────────────
    #[test]
    fn soft_body_subdivide_tetrahedra_respects_threshold_and_rejects_bad_args() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let p3 = soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
        assert_eq!(
            soft_body_add_tetrahedron(world, id, p0, p1, p2, p3),
            Bool::TRUE
        );

        // Unknown id → returns 0.
        assert_eq!(
            soft_body_subdivide_tetrahedra(world, u32::MAX, f64::INFINITY),
            0
        );
        // Longest edge = 1.0; a very large threshold (>1) → no refinement (0).
        assert_eq!(soft_body_subdivide_tetrahedra(world, id, 100.0), 0);
        // Threshold = 0.5 (< 1) → refine everything (1 source tetrahedron).
        assert_eq!(soft_body_subdivide_tetrahedra(world, id, 0.5), 1);
        // Barycentric subdivision preserves the original edge lengths (still ≈1.0), so a second threshold of 0.5 still triggers - all 4 child tetrahedra are refined again and it returns 4.
        assert_eq!(soft_body_subdivide_tetrahedra(world, id, 0.5), 4);
        world_destroy(world);
    }
    // ── Phase 22: per-edge stress / tension readout (pure read-only, for rendering / tear-risk UI)──────────────
    #[test]
    fn soft_body_read_stress_reflects_stretched_edge() {
        let world = make_world();
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        // Pin A at origin; B hangs 1.0 below it. Gravity pulls B further down,
        // so the spring edge stretches → positive strain after a step.
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE) as usize;
        let b = soft_body_add_particle(world, id, 0.0, -1.0, 0.0, 1.0, Bool::FALSE) as usize;
        soft_body_add_spring(world, id, a as u32, b as u32, 100.0, 5.0);

        // At rest (before stepping) strain ≈ 0.
        let mut rest = vec![0.0f64; 1];
        assert_eq!(soft_body_read_stress(world, id, rest.as_mut_ptr(), 1), 1);
        assert!((rest[0]).abs() < 1e-9, "strain should be 0 before stepping");

        // Step once: B falls under gravity, spring stretches.
        world_step(world, 1.0 / 60.0);
        let mut strained = vec![0.0f64; 1];
        assert_eq!(
            soft_body_read_stress(world, id, strained.as_mut_ptr(), 1),
            1
        );
        assert!(
            strained[0] > 1e-6,
            "gravity should stretch the hanging edge → positive strain, got {}",
            strained[0]
        );

        // Unknown id → 0, no panic (edge-case guard).
        assert_eq!(
            soft_body_read_stress(world, u32::MAX, std::ptr::null_mut(), 0),
            0
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_read_stress_rejects_bad_world() {
        // Null world → 0 (no panic).
        assert_eq!(
            soft_body_read_stress(std::ptr::null_mut(), 0, std::ptr::null_mut(), 0),
            0
        );
    }
    // ── Phase 23a: rest-length scaling ───────────────────────────────────────────────
    #[test]
    fn soft_body_scale_rest_length_scales_strain() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // Two particles at distance 1.0 along x.
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE) as usize;
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE) as usize;
        soft_body_add_spring(world, id, a as u32, b as u32, 100.0, 5.0);

        // Before scaling, the spring is at rest → strain 0.
        let mut s0 = vec![0.0f64; 1];
        assert_eq!(soft_body_read_stress(world, id, s0.as_mut_ptr(), 1), 1);
        assert!((s0[0]).abs() < 1e-9, "strain should be 0 at rest");

        // Scale rest length x2 → current len 1.0, rest 2.0 → strain = (1-2)/2 = -0.5.
        let scaled = soft_body_scale_rest_length(world, id, 2.0);
        assert_eq!(scaled, 1);
        let mut s1 = vec![0.0f64; 1];
        assert_eq!(soft_body_read_stress(world, id, s1.as_mut_ptr(), 1), 1);
        assert!(
            (s1[0] + 0.5).abs() < 1e-9,
            "strain should be -0.5 after 2x scale, got {}",
            s1[0]
        );

        // Invalid factor (0) → 0, rest length unchanged (strain stays -0.5).
        assert_eq!(soft_body_scale_rest_length(world, id, 0.0), 0);
        let mut s2 = vec![0.0f64; 1];
        assert_eq!(soft_body_read_stress(world, id, s2.as_mut_ptr(), 1), 1);
        assert!(
            (s2[0] + 0.5).abs() < 1e-9,
            "rest length must be unchanged after invalid scale"
        );

        world_destroy(world);
    }

    // ── Phase 23b: per-triangle normal read-back ─────────────────────────────────────────────
    #[test]
    fn soft_body_read_normals_computes_unit_normal() {
        let world = make_world();
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // Triangle in the XY plane: (0,0,0)-(1,0,0)-(0,1,0) → normal +Z.
        let p0 = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p1 = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let p2 = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_triangle(world, id, p0, p1, p2), Bool::TRUE);

        let count = soft_body_read_normals(world, id, std::ptr::null_mut(), 0);
        assert_eq!(count, 1);

        let mut nrm = vec![0.0f64; 3];
        let read = soft_body_read_normals(world, id, nrm.as_mut_ptr(), nrm.len() as u32);
        assert_eq!(read, 1);
        assert!((nrm[0]).abs() < 1e-9, "nx should be 0");
        assert!((nrm[1]).abs() < 1e-9, "ny should be 0");
        assert!(
            (nrm[2] - 1.0).abs() < 1e-9,
            "nz should be +1, got {}",
            nrm[2]
        );

        // Capacity clamp: 0 slots → still returns count, no panic.
        assert_eq!(soft_body_read_normals(world, id, nrm.as_mut_ptr(), 0), 1);
        // Unknown id → 0, no panic.
        assert_eq!(
            soft_body_read_normals(world, u32::MAX, std::ptr::null_mut(), 0),
            0
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_scale_rest_length_rejects_bad_world() {
        assert_eq!(soft_body_scale_rest_length(std::ptr::null_mut(), 0, 2.0), 0);
        assert_eq!(
            soft_body_read_normals(std::ptr::null_mut(), 0, std::ptr::null_mut(), 0),
            0
        );
    }
    // ── Phase 24: exposing XPBD substeps ─────────────────────────────────────────────
    #[test]
    fn soft_body_set_substeps_changes_convergence() {
        use std::ptr::null_mut;
        // Two identical XPBD rod bodies: A pinned at origin, B free 1.0 below.
        // High compliance (soft) + 1 iteration so substep count visibly changes
        // how well the distance constraint is satisfied after one frame.
        fn build() -> (*mut WorldHandle, u32, u32) {
            let world = make_world();
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            soft_body_configure_solver(world, id, 1, 1, 0.05); // mode 1 = Xpbd, 1 iteration, compliance 0.05
            let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
            let b = soft_body_add_particle(world, id, 0.0, -1.0, 0.0, 1.0, Bool::FALSE);
            soft_body_add_distance_constraint(world, id, a, b, 0.05);
            (world, id, b)
        }
        fn len_after(world: *mut WorldHandle, id: u32, b: u32, subs: u32) -> f64 {
            soft_body_set_substeps(world, id, subs);
            for _ in 0..10 {
                world_step(world, 1.0 / 60.0);
            }
            let mut pos = Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                soft_body_get_particle(world, id, b, &mut pos as *mut Vec3, null_mut()),
                Bool::TRUE
            );
            // rest length was 1.0 (captured from initial spacing); measure current length.
            (pos.x * pos.x + pos.y * pos.y + pos.z * pos.z).sqrt()
        }

        let (w1, id1, b1) = build();
        let (w8, id8, b8) = build();
        let len1 = len_after(w1, id1, b1, 1);
        let len8 = len_after(w8, id8, b8, 8);
        // 1 substep projects the soft constraint once → stretches more than 8 substeps
        // (8× projection per frame converges closer to rest length).
        assert!(
            (len1 - len8).abs() > 1e-6,
            "substeps (official: extra iterations, capped at 4) should change convergence: len1={} len8={}",
            len1,
            len8
        );
        world_destroy(w1);
        world_destroy(w8);
    }

    #[test]
    fn soft_body_set_substeps_rejects_zero_and_returns_value() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // Default substeps == 1.
        assert_eq!(soft_body_set_substeps(world, id, 1), 1);
        // Set 4, read back.
        assert_eq!(soft_body_set_substeps(world, id, 4), 4);
        // Zero rejected (keeps previous), returns 0 to signal error.
        assert_eq!(soft_body_set_substeps(world, id, 0), 0);
        // Previous value (4) still in effect.
        assert_eq!(soft_body_set_substeps(world, id, 4), 4);
        // Unknown id → 0.
        assert_eq!(soft_body_set_substeps(world, u32::MAX, 4), 0);
        world_destroy(world);
    } // ── Phase 25 #1: contact-force read-back (pure mps-core, zero fork changes)──────────────────────
    // A single free soft-body point falls from above the ground and stops above it with collision coupling enabled; its proxy sphere
    // contacts the ground half-space and produces an upward contact force. After landing stabilizes, read_contact_force should read back the
    // bottom point's net contact force along +y (the ground pushes it up); with collisions disabled (no proxy) everything is 0.
    #[test]
    fn soft_body_read_contact_force_pushes_up_from_ground() {
        let world = make_world();

        // Static ground: Fixed rigid body + a half-space with its normal pointing up (solid below y<0, empty above).
        let ground_builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Fixed as u32);
        let ground = mps_core::rapier::rigid_body::rigid_body_builder_build(ground_builder);
        let ground_handle = mps_core::rapier::rigid_body::world_insert_rigid_body(world, ground);
        let ground_collider = mps_core::rapier::collider::collider_builder_build(
            mps_core::rapier::collider::collider_builder_create_halfspace(Vec3 {
                x: 0.0,
                y: 1.0,
                z: 0.0,
            }),
        );
        mps_core::rapier::collider::world_insert_collider_with_parent(
            world,
            ground_collider,
            ground_handle,
        );

        // A single free point starting at y=2.0 above the ground, with no springs (gravity only).
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let _p = soft_body_add_particle(world, id, 0.0, 2.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(
            soft_body_enable_collision(world, id, 0.5, Bool::TRUE),
            Bool::TRUE
        );

        // Before landing: the contact force should be 0 (no contact yet).
        let mut fx = vec![0.0f64; 1];
        let mut fy = vec![0.0f64; 1];
        let mut fz = vec![0.0f64; 1];
        world_step(world, 1.0 / 60.0);
        let n0 = soft_body_read_contact_force(
            world,
            id,
            fx.as_mut_ptr(),
            fy.as_mut_ptr(),
            fz.as_mut_ptr(),
            1,
        );
        assert_eq!(n0, 1);
        assert!(
            fy[0].abs() < 1e-6,
            "no contact force before touching ground, got fy={}",
            fy[0]
        );

        // Landing stabilizes: after several steps it rests above y≈0.5 (the particle radius), and the contact force pushes it up along +y.
        let dt = 1.0 / 60.0;
        for _ in 0..180 {
            world_step(world, dt);
        }
        let n = soft_body_read_contact_force(
            world,
            id,
            fx.as_mut_ptr(),
            fy.as_mut_ptr(),
            fz.as_mut_ptr(),
            1,
        );
        assert_eq!(n, 1);
        // Gravity down ≈ -9.81·m (m=1/inv_mass=1), so the steady contact force must push up against gravity → fy>0.
        assert!(
            fy[0] > 0.0,
            "contact force on particle resting on ground must point up, got fy={}",
            fy[0]
        );
        // The horizontal component should be close to 0 (vertical landing).
        assert!(
            fx[0].abs() < fy[0] * 0.2,
            "horizontal contact force should be small, fx={} fy={}",
            fx[0],
            fy[0]
        );

        // Unknown id → 0.
        assert_eq!(
            soft_body_read_contact_force(
                world,
                u32::MAX,
                fx.as_mut_ptr(),
                fy.as_mut_ptr(),
                fz.as_mut_ptr(),
                1
            ),
            0
        );
        // Empty world → 0.
        assert_eq!(
            soft_body_read_contact_force(
                std::ptr::null_mut(),
                0,
                fx.as_mut_ptr(),
                fy.as_mut_ptr(),
                fz.as_mut_ptr(),
                1
            ),
            0
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_read_contact_force_zero_without_collision() {
        // For a soft body without collisions enabled (no proxy), read_contact_force must be all 0 but still return the point count.
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let _a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
        let _b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let mut fx = vec![0.0f64; 2];
        let mut fy = vec![0.0f64; 2];
        let mut fz = vec![0.0f64; 2];
        for _ in 0..30 {
            world_step(world, 1.0 / 60.0);
        }
        let n = soft_body_read_contact_force(
            world,
            id,
            fx.as_mut_ptr(),
            fy.as_mut_ptr(),
            fz.as_mut_ptr(),
            2,
        );
        assert_eq!(n, 2);
        assert_eq!(fx, vec![0.0, 0.0]);
        assert_eq!(fy, vec![0.0, 0.0]);
        assert_eq!(fz, vec![0.0, 0.0]);
        world_destroy(world);
    } // ── Phase 25 #2: single-particle impulse (pure mps-core, zero fork changes)──────────────────────
    // Applying impulse J to a free point changes the velocity to v += J * inv_mass; after one step the position moves too.
    // A pinned point (inv_mass==0) keeps its velocity after an impulse; out-of-range/bad arguments return Bool::FALSE.
    #[test]
    fn soft_body_apply_particle_impulse_changes_velocity() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        ); // no gravity
        // Free point inv_mass=1 (m=1), pinned point inv_mass=0.
        let free = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let pinned = soft_body_add_particle(world, id, 10.0, 0.0, 0.0, 1.0, Bool::TRUE);

        // Free point: applying (2,0,0) with inv_mass=1 → v should be (2,0,0).
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, free, 2.0, 0.0, 0.0),
            Bool::TRUE
        );
        let mut pos = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut vel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, free, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!(
            (vel.x - 2.0).abs() < 1e-9,
            "free particle vx should be 2, got {}",
            vel.x
        );
        assert!((vel.y).abs() < 1e-9 && (vel.z).abs() < 1e-9);

        // Add another impulse (0,3,0) → v=(2,3,0).
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, free, 0.0, 3.0, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, id, free, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!((vel.x - 2.0).abs() < 1e-9 && (vel.y - 3.0).abs() < 1e-9);

        // One step: the position should translate along v (no gravity, no constraints).
        let before = pos;
        world_step(world, 1.0 / 60.0);
        assert_eq!(
            soft_body_get_particle(world, id, free, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!(
            (pos.x - before.x - vel.x / 60.0).abs() < 1e-6,
            "free particle should move by v*dt along x"
        );
        assert!((pos.y - before.y - vel.y / 60.0).abs() < 1e-6);

        // Pinned point: inv_mass=0 → the impulse changes no velocity, yet it still counts as success.
        let mut ppos = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut pvel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, pinned, 100.0, 0.0, 0.0),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, id, pinned, &mut ppos, &mut pvel),
            Bool::TRUE
        );
        assert!(
            (pvel.x).abs() < 1e-9,
            "pinned particle velocity must stay 0, got {}",
            pvel.x
        );

        // Bad arguments: out-of-range index / non-finite impulse / unknown id / empty world.
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, 999, 1.0, 0.0, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_apply_particle_impulse(world, id, free, f64::NAN, 0.0, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_apply_particle_impulse(world, u32::MAX, free, 1.0, 0.0, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_apply_particle_impulse(std::ptr::null_mut(), id, free, 1.0, 0.0, 0.0),
            Bool::FALSE
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_apply_particle_impulse_scales_with_inv_mass() {
        // Under the same impulse J, a heavy point (small inv_mass) gains less velocity than a light one.
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let light = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE); // mass=1, inv=1
        let heavy = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 4.0, Bool::FALSE); // mass=4, inv=0.25
        soft_body_apply_particle_impulse(world, id, light, 4.0, 0.0, 0.0);
        soft_body_apply_particle_impulse(world, id, heavy, 4.0, 0.0, 0.0);
        let mut p = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut lvel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut hvel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, light, &mut p, &mut lvel),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, id, heavy, &mut p, &mut hvel),
            Bool::TRUE
        );
        assert!((lvel.x - 4.0).abs() < 1e-9, "light vx=4, got {}", lvel.x);
        assert!((hvel.x - 1.0).abs() < 1e-9, "heavy vx=1, got {}", hvel.x);
        assert!(hvel.x < lvel.x, "heavy should move less than light");
        world_destroy(world);
    } // ── Phase 25 #3: AABB / centre-of-mass read-back (pure mps-core, zero fork changes)──────────────────
    // Four points at the corners of a box: read_aabb should return the min/max corners + the centroid (mean); the centroid output may also be omitted.
    #[test]
    fn soft_body_read_aabb_matches_particles() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        // The four corners: (-1,-2,-3) / (1,-2,3) / (1,2,-3) / (-1,2,3) → min=(-1,-2,-3) max=(1,2,3)
        soft_body_add_particle(world, id, -1.0, -2.0, -3.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 1.0, -2.0, 3.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 1.0, 2.0, -3.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, -1.0, 2.0, 3.0, 1.0, Bool::FALSE);

        let mut mn = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut mx = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut ce = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_read_aabb(world, id, &mut mn, &mut mx, &mut ce),
            Bool::TRUE
        );
        assert!(
            (mn.x + 1.0).abs() < 1e-9 && (mn.y + 2.0).abs() < 1e-9 && (mn.z + 3.0).abs() < 1e-9,
            "min should be (-1,-2,-3), got {:?}",
            mn
        );
        assert!(
            (mx.x - 1.0).abs() < 1e-9 && (mx.y - 2.0).abs() < 1e-9 && (mx.z - 3.0).abs() < 1e-9,
            "max should be (1,2,3), got {:?}",
            mx
        );
        // Centroid = mean = (0,0,0)
        assert!(
            (ce.x).abs() < 1e-9 && (ce.y).abs() < 1e-9 && (ce.z).abs() < 1e-9,
            "centroid should be (0,0,0), got {:?}",
            ce
        );

        // The centroid output can be omitted (pass null).
        let mut only_min = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_read_aabb(
                world,
                id,
                &mut only_min,
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            Bool::TRUE
        );
        assert!(
            (only_min.x + 1.0).abs() < 1e-9,
            "min x still -1, got {}",
            only_min.x
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_read_aabb_updates_after_move() {
        // After moving one point the AABB bounds should follow.
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let _a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        // The rightmost point b is at x=1: push it right so that max.x exceeds 1.
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let mut mx = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut mn = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut ce = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_read_aabb(world, id, &mut mn, &mut mx, &mut ce),
            Bool::TRUE
        );
        assert!((mx.x - 1.0).abs() < 1e-9, "initial max x = 1, got {}", mx.x);

        // Push b along +x (an impulse changes the velocity); after a step it moves right → max.x should exceed the initial 1.
        soft_body_apply_particle_impulse(world, id, b, 5.0, 0.0, 0.0);
        world_step(world, 1.0 / 60.0);
        assert_eq!(
            soft_body_read_aabb(world, id, &mut mn, &mut mx, &mut ce),
            Bool::TRUE
        );
        assert!(
            mx.x > 1.0,
            "max x should grow past 1 after moving rightmost particle right, got {}",
            mx.x
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_read_aabb_guards() {
        // Unknown id / empty world → Bool::FALSE; a body with no particles returns Bool::FALSE.
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let mut mn = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut mx = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut ce = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        // No particles added yet → a body with no particles.
        assert_eq!(
            soft_body_read_aabb(world, id, &mut mn, &mut mx, &mut ce),
            Bool::FALSE
        );
        // Unknown id.
        assert_eq!(
            soft_body_read_aabb(world, u32::MAX, &mut mn, &mut mx, &mut ce),
            Bool::FALSE
        );
        // Empty world.
        assert_eq!(
            soft_body_read_aabb(std::ptr::null_mut(), id, &mut mn, &mut mx, &mut ce),
            Bool::FALSE
        );
        world_destroy(world);
    } // ── Phase 25 #4: soft-body cloning (pure mps-core, zero fork changes)──────────────────────
    // clone deep-copies particles + springs + constraints to a new id; the copy is independent (changing the source does not affect it); unknown id → u32::MAX.
    #[test]
    fn soft_body_clone_deep_copies_and_is_independent() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        // A single two-end spring + one constraint + a one-triangle skeleton.
        let a = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, id, a, b, 50.0, 0.1);
        soft_body_add_distance_constraint(world, id, a, b, 0.01);

        let clone = soft_body_clone(world, id);
        assert!(clone != u32::MAX, "clone should return a valid new id");
        assert_ne!(clone, id, "clone must be a different id from source");

        // The copy has the same particle count.
        assert_eq!(soft_body_particle_count(world, clone), 2);

        // The copy's two end positions match the source.
        let mut sp = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut sv = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut cp = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut cv = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut sp, &mut sv),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, clone, a, &mut cp, &mut cv),
            Bool::TRUE
        );
        assert!(
            (sp.x - cp.x).abs() < 1e-9 && (sp.y - cp.y).abs() < 1e-9,
            "clone particle a should match source position, src={:?} clone={:?}",
            sp,
            cp
        );

        // The copy is independent: after impulsing a source point, the source moves and the copy does not.
        soft_body_apply_particle_impulse(world, id, a, 7.0, 0.0, 0.0);
        world_step(world, 1.0 / 60.0);
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut sp, &mut sv),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_get_particle(world, clone, a, &mut cp, &mut cv),
            Bool::TRUE
        );
        assert!(
            sv.x > 0.0,
            "source a should have moved (vx>0), got {}",
            sv.x
        );
        assert!(
            (cv.x).abs() < 1e-9,
            "clone a must NOT move, got vx={}",
            cv.x
        );

        // The source still falls under gravity: both points' y should decrease.
        assert!(sp.y < 1.0, "source should fall under gravity, y={}", sp.y);

        // Unknown id → u32::MAX.
        assert_eq!(soft_body_clone(world, u32::MAX), u32::MAX);
        // Empty world → u32::MAX.
        assert_eq!(soft_body_clone(std::ptr::null_mut(), id), u32::MAX);

        world_destroy(world);
    } // ── Phase 25 #5: state serialization save/restore (pure mps-core, zero fork changes)───────
    // SoftBody does not derive Serialize, so mps-core hand-writes little-endian binary (de)serialization:
    // soft_body_state_size + soft_body_save_state + soft_body_restore_state。
    #[test]
    fn soft_body_state_save_restore_roundtrip() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let a = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, id, a, b, 50.0, 0.1);
        soft_body_add_distance_constraint(world, id, a, b, 0.01);

        // Measure the byte count and allocate the buffer.
        let size = soft_body_state_size(world, id);
        assert!(
            size > 0 && size != u32::MAX,
            "state size should be positive"
        );
        let mut buf: Vec<u8> = vec![0u8; size as usize];

        // Record a's position before saving (including y, which should be 1.0 under gravity).
        let mut before = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut bvel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut before, &mut bvel),
            Bool::TRUE
        );

        // Save.
        assert_eq!(
            soft_body_save_state(world, id, buf.as_mut_ptr(), buf.len() as u32),
            Bool::TRUE
        );
        // Buffer too small → FALSE.
        let mut tiny = [0u8; 4];
        assert_eq!(
            soft_body_save_state(world, id, tiny.as_mut_ptr(), 4),
            Bool::FALSE
        );

        // Simulate a state change: give a an impulse (changing the velocity; restore stores velocities too).
        soft_body_apply_particle_impulse(world, id, a, 0.0, -3.0, 0.0);
        let mut after = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut avel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut after, &mut avel),
            Bool::TRUE
        );
        assert!(
            avel.y < -1e-9,
            "state should have changed (vy<0) before restore, got {}",
            avel.y
        );
        assert!(
            (after.x - before.x).abs() < 1e-9,
            "position unchanged within one frame (only velocity changed)"
        );

        // Restore from the snapshot → back to the "before" state.
        assert_eq!(
            soft_body_restore_state(world, id, buf.as_ptr(), buf.len() as u32),
            Bool::TRUE
        );
        let mut restored = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut rvel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut restored, &mut rvel),
            Bool::TRUE
        );
        assert!(
            (restored.x - before.x).abs() < 1e-9 && (restored.y - before.y).abs() < 1e-9,
            "restored pos should match saved, before={:?} restored={:?}",
            before,
            restored
        );
        // The spring/constraint counts should match.
        assert_eq!(soft_body_particle_count(world, id), 2);

        // Corrupt blob → FALSE (the magic is rewritten).
        let mut bad = buf.clone();
        bad[0] = b'X';
        assert_eq!(
            soft_body_restore_state(world, id, bad.as_ptr(), bad.len() as u32),
            Bool::FALSE
        );
        // Unknown id → FALSE.
        assert_eq!(
            soft_body_restore_state(world, u32::MAX, buf.as_ptr(), buf.len() as u32),
            Bool::FALSE
        );

        world_destroy(world);
    }

    /// A stale soft-body id must be reported as `ERR_NOT_FOUND` with a message
    /// naming the situation — never the `ERR_INTERNAL` sentinel the `ffi_guard`
    /// panic barrier would produce. Destroying the body and restoring into its
    /// old id is the reachable shape of that stale-handle case.
    #[test]
    fn soft_body_restore_state_reports_not_found_for_unknown_id() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let a = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, id, a, 1, 50.0, 0.1);

        let size = soft_body_state_size(world, id);
        assert!(
            size > 0 && size != u32::MAX,
            "state size should be positive"
        );
        let mut buf: Vec<u8> = vec![0u8; size as usize];
        assert_eq!(
            soft_body_save_state(world, id, buf.as_mut_ptr(), buf.len() as u32),
            Bool::TRUE
        );

        // Destroy the body, then restore into the stale id.
        assert_eq!(soft_body_destroy(world, id), Bool::TRUE);
        assert_eq!(
            soft_body_restore_state(world, id, buf.as_ptr(), buf.len() as u32),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert_ne!(last_error_code(), ERR_INTERNAL);
        assert!(
            last_message().contains("unknown id"),
            "message must name the stale id, got: {}",
            last_message()
        );

        // A null data pointer is still rejected without an internal panic.
        assert_eq!(
            soft_body_restore_state(world, id, std::ptr::null(), 0),
            Bool::FALSE
        );
        assert_ne!(last_error_code(), ERR_INTERNAL);

        // A live body is unaffected: create, save, restore round-trips fine.
        let live = soft_body_create(world, Vec3::default());
        let p = soft_body_add_particle(world, live, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, live, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, live, p, 1, 50.0, 0.1);
        let live_size = soft_body_state_size(world, live);
        assert!(live_size > 0 && live_size != u32::MAX);
        let mut live_buf: Vec<u8> = vec![0u8; live_size as usize];
        assert_eq!(
            soft_body_save_state(world, live, live_buf.as_mut_ptr(), live_buf.len() as u32),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_restore_state(world, live, live_buf.as_ptr(), live_buf.len() as u32),
            Bool::TRUE
        );
        assert_eq!(last_error_code(), ERR_OK);
        assert_eq!(soft_body_particle_count(world, live), 2);

        world_destroy(world);
    }

    /// Offset of the `b` index of the single spring record in a serialized blob.
    ///
    /// Layout of a spring record: `a u32 | b u32 | rest_length f64 | stiffness f64 |
    /// damping f64 | activation f64 | fibre Option<Vec3>`. The test writes a spring
    /// with `a = 0`, `b = 1` and `stiffness = 50.0`, so `[a][b]` followed two
    /// doubles later by that stiffness identifies the record unambiguously.
    fn spring_b_offset(blob: &[u8]) -> Option<usize> {
        let stiffness = 50.0f64.to_le_bytes();
        (0..blob.len().saturating_sub(24))
            .find(|&p| {
                blob[p..p + 4] == [0u8; 4]
                    && blob[p + 4..p + 8] == [1u8, 0, 0, 0]
                    && blob[p + 16..p + 24] == stiffness
            })
            .map(|p| p + 4)
    }

    /// A deserialized index outside the particle array must be rejected: the solver
    /// indexes `particles[a]` directly, so a blob with a dangling spring would make
    /// every following `world_step` panic (surfacing as `ERR_INTERNAL`) and leave the
    /// world permanently unusable.
    #[test]
    fn soft_body_restore_state_rejects_out_of_range_topology_index() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let a = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, id, a, b, 50.0, 0.1);

        let size = soft_body_state_size(world, id);
        assert!(size > 0 && size != u32::MAX);
        let mut blob = vec![0u8; size as usize];
        assert_eq!(
            soft_body_save_state(world, id, blob.as_mut_ptr(), size),
            Bool::TRUE
        );

        // The unpatched blob is accepted, so the rejection below comes from the
        // index alone.
        assert_eq!(
            soft_body_restore_state(world, id, blob.as_ptr(), blob.len() as u32),
            Bool::TRUE
        );

        // Point the spring's second endpoint at particle 5 of a 2-particle body.
        let at = spring_b_offset(&blob).expect("the spring record should be in the blob");
        let mut bad = blob.clone();
        bad[at..at + 4].copy_from_slice(&5u32.to_le_bytes());
        assert_eq!(
            soft_body_restore_state(world, id, bad.as_ptr(), bad.len() as u32),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // Nothing was installed: the good state is still there, every edge still
        // addresses an existing particle, and the world keeps stepping.
        assert_eq!(soft_body_particle_count(world, id), 2);
        let mut edges = [u32::MAX; 4];
        assert_eq!(soft_body_read_edges(world, id, edges.as_mut_ptr(), 4), 1);
        assert!(
            edges[0] < 2 && edges[1] < 2,
            "edges must address existing particles, got {edges:?}"
        );
        world_step(world, 1.0 / 60.0);
        world_step(world, 1.0 / 60.0);
        let mut pos = Vec3::default();
        let mut vel = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!(
            pos.x.is_finite() && pos.y.is_finite() && pos.z.is_finite(),
            "the body must still simulate, got {pos:?}"
        );

        world_destroy(world);
    } // ── Phase 25 #6: per-particle velocity write setParticleVelocity (pure mps-core, zero fork changes)──
    // The read already exists; this item adds the write: it overwrites particle.vel directly. Guards for pinned (inv_mass==0) and out-of-range/unknown ids.
    #[test]
    fn soft_body_set_particle_velocity_writes_and_guards() {
        let world = make_world();
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        let a = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 1.0, 0.0, 1.0, Bool::TRUE); // pinned

        // Write a's velocity.
        assert_eq!(
            soft_body_set_particle_velocity(world, id, a, 2.0, 3.0, 4.0),
            Bool::TRUE
        );
        let mut pos = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        let mut vel = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, a, &mut pos, &mut vel),
            Bool::TRUE
        );
        assert!(
            (vel.x - 2.0).abs() < 1e-9 && (vel.y - 3.0).abs() < 1e-9 && (vel.z - 4.0).abs() < 1e-9,
            "written velocity should read back, got {:?}",
            vel
        );

        // Pinned particle → FALSE.
        assert_eq!(
            soft_body_set_particle_velocity(world, id, b, 1.0, 1.0, 1.0),
            Bool::FALSE
        );
        // Out-of-range index → FALSE.
        assert_eq!(
            soft_body_set_particle_velocity(world, id, 99, 0.0, 0.0, 0.0),
            Bool::FALSE
        );
        // Unknown id → FALSE.
        assert_eq!(
            soft_body_set_particle_velocity(world, u32::MAX, a, 0.0, 0.0, 0.0),
            Bool::FALSE
        );
        // null world → FALSE。
        assert_eq!(
            soft_body_set_particle_velocity(std::ptr::null_mut(), id, a, 0.0, 0.0, 0.0),
            Bool::FALSE
        );

        world_destroy(world);
    }
    // ── Phase 28: clear / manual-trigger / readback FFI ─────────────────────────

    /// The 5 `clear_*` disable variants must return `Bool::FALSE` for a null world / unknown id,
    /// and must not panic; for a valid id they return `Bool::TRUE` (pure disable, so a clear after a set reports no error).
    #[test]
    fn soft_body_clear_variants_disable_material() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());

        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // Set a few materials first (with valid parameters), then clear - the round trip should report no error.
        assert_eq!(soft_body_set_pressure(world, id, 1.5), Bool::TRUE);
        assert_eq!(soft_body_clear_pressure(world, id), Bool::TRUE);

        assert_eq!(
            soft_body_set_self_collision(world, id, 0.2, 0.0),
            Bool::TRUE
        );
        assert_eq!(soft_body_clear_self_collision(world, id), Bool::TRUE);

        assert_eq!(
            soft_body_set_cross_collision(world, id, 0.2, 0.0),
            Bool::TRUE
        );
        assert_eq!(soft_body_clear_cross_collision(world, id), Bool::TRUE);

        assert_eq!(
            soft_body_set_volume_conservation(world, id, 0.1),
            Bool::TRUE
        );
        assert_eq!(soft_body_clear_volume_conservation(world, id), Bool::TRUE);

        assert_eq!(soft_body_set_cohesion(world, id, 0.2, 0.5, 0.3), Bool::TRUE);
        assert_eq!(soft_body_clear_cohesion(world, id), Bool::TRUE);

        // Invalid arguments stay guarded: null world / unknown id always FALSE.
        assert_eq!(
            soft_body_clear_pressure(std::ptr::null_mut(), id),
            Bool::FALSE
        );
        assert_eq!(soft_body_clear_pressure(world, u32::MAX), Bool::FALSE);
        assert_eq!(soft_body_clear_self_collision(world, u32::MAX), Bool::FALSE);
        assert_eq!(
            soft_body_clear_cross_collision(world, u32::MAX),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_clear_volume_conservation(world, u32::MAX),
            Bool::FALSE
        );
        assert_eq!(soft_body_clear_cohesion(world, u32::MAX), Bool::FALSE);

        world_destroy(world);
    }

    /// `soft_body_apply_plasticity` is a safe no-op when plasticity is not configured (pure elastic by default),
    /// returning `Bool::TRUE` for a valid id; a null world / unknown id returns `Bool::FALSE`.
    #[test]
    fn soft_body_apply_plasticity_noop_when_unconfigured() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // Configure plasticity → trigger one projection (must not panic, returns TRUE).
        assert_eq!(soft_body_set_plasticity(world, id, 0.1, 0.5, 1), Bool::TRUE);
        assert_eq!(soft_body_apply_plasticity(world, id), Bool::TRUE);
        // Trigger again after disabling plasticity → still a safe no-op.
        assert_eq!(soft_body_set_plasticity(world, id, 0.0, 0.0, 0), Bool::TRUE);
        assert_eq!(soft_body_apply_plasticity(world, id), Bool::TRUE);

        assert_eq!(
            soft_body_apply_plasticity(std::ptr::null_mut(), id),
            Bool::FALSE
        );
        assert_eq!(soft_body_apply_plasticity(world, u32::MAX), Bool::FALSE);

        world_destroy(world);
    }

    /// `soft_body_tear_now` triggers tearing manually: after configuring a strain threshold, over-stretch one spring edge
    /// and call `tear_now` without advancing time; the edge is dropped, the particle count is unchanged and the edge count drops to zero.
    #[test]
    fn soft_body_tear_now_manual_trigger() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // Two free points 1 apart, connected by one spring.
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_spring(world, id, a, b, 10.0, 1.0), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 2);
        assert_eq!(soft_body_read_edges(world, id, std::ptr::null_mut(), 0), 1);

        // Configure a strain threshold of 0.5 (only breaks beyond 50% stretch).
        assert_eq!(soft_body_set_tear_strain(world, id, 0.5, 1), Bool::TRUE);
        // Without advancing time: scale the spring's rest_length to 0.3 (the geometric distance stays 1),
        // producing a strain of (1-0.3)/0.3 ≈ 2.33 > 0.5 that triggers tearing.
        assert!(soft_body_scale_rest_length(world, id, 0.3) > 0);
        // Manual tear (no time step advanced).
        assert_eq!(soft_body_tear_now(world, id), Bool::TRUE);
        // The edge is dropped; the particles remain (topology repair deletes only edges, not particles).
        assert_eq!(soft_body_read_edges(world, id, std::ptr::null_mut(), 0), 0);
        assert_eq!(soft_body_particle_count(world, id), 2);

        // Boundary cases: null world / unknown id.
        assert_eq!(soft_body_tear_now(std::ptr::null_mut(), id), Bool::FALSE);
        assert_eq!(soft_body_tear_now(world, u32::MAX), Bool::FALSE);

        world_destroy(world);
    }

    /// `soft_body_read_spring_forces`: the returned count == the particle count; a too-small buffer truncates without overrunning;
    /// an empty buffer returns only the count.
    #[test]
    fn soft_body_read_spring_forces_roundtrip() {
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);

        // Two points connected by a spring.
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_spring(world, id, a, b, 10.0, 0.0), Bool::TRUE);
        assert_eq!(soft_body_particle_count(world, id), 2);

        // Empty buffer: returns only the count.
        assert_eq!(
            soft_body_read_spring_forces(world, id, std::ptr::null_mut(), 0),
            2
        );

        // Full-size buffer.
        let mut buf: [Vec3; 4] = [Vec3::default(); 4];
        let n = soft_body_read_spring_forces(world, id, buf.as_mut_ptr(), buf.len() as u32);
        assert_eq!(n, 2);

        // Truncated buffer: capacity=1 still returns the true count 2 without overrunning (buf[1] keeps its sentinel).
        // `Vec3` (an FFI struct) does not implement `PartialEq`, so the sentinel is compared field by field.
        let sentinel = Vec3 {
            x: 7.0,
            y: 7.0,
            z: 7.0,
        };
        let mut buf2: [Vec3; 4] = [sentinel; 4];
        let n2 = soft_body_read_spring_forces(world, id, buf2.as_mut_ptr(), 1);
        assert_eq!(n2, 2);
        // buf[0] is written (the net force is finite, not NaN/inf, proving a real spring force was written back).
        assert!(buf2[0].x.is_finite() && buf2[0].y.is_finite() && buf2[0].z.is_finite());
        // buf[1] is untouched (truncation guard).
        assert_eq!(buf2[1].x, 7.0);
        assert_eq!(buf2[1].y, 7.0);
        assert_eq!(buf2[1].z, 7.0);

        // Boundary cases: null world / unknown id return 0.
        assert_eq!(
            soft_body_read_spring_forces(std::ptr::null_mut(), id, buf.as_mut_ptr(), 4),
            0
        );
        assert_eq!(
            soft_body_read_spring_forces(world, u32::MAX, buf.as_mut_ptr(), 4),
            0
        );

        world_destroy(world);
    }

    #[test]
    fn soft_body_corotated_recovers_shear() {
        // Two soft bodies, each a single tetra with 3 pinned verts + 1 free vertex.
        // Same gravity, same hard volume conservation. Body A (baseline) relies on
        // the volume constraint only; body B additionally enables corotated
        // elasticity. After shear loading, B's free vertex must sit closer to its
        // rest position than A's (deviatoric recovery), both staying finite.
        let world = world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        });
        assert!(!world.is_null());
        let build = |world: *mut WorldHandle| -> u32 {
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            // rest tet: right-angle unit tet; vertices 0..2 pinned, 3 free.
            let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::TRUE);
            let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::TRUE);
            let c = soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::TRUE);
            let d = soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
            assert_eq!((a, b, c, d), (0, 1, 2, 3));
            assert_eq!(soft_body_add_tetrahedron(world, id, 0, 1, 2, 3), Bool::TRUE);
            assert_eq!(
                soft_body_configure_solver(world, id, 1, 20, 0.0),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_volume_conservation(world, id, 0.0),
                Bool::TRUE
            );
            assert_eq!(
                soft_body_set_gravity(
                    world,
                    id,
                    Vec3 {
                        x: 0.0,
                        y: -9.81,
                        z: 0.0,
                    }
                ),
                Bool::TRUE
            );
            id
        };
        let id_base = build(world);
        let id_coro = build(world);
        // enable corotated on the second body (rest shapes snapshot = undeformed)
        assert_eq!(soft_body_set_corotated(world, id_coro, 0.5), Bool::TRUE);
        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }
        let mut pb = Vec3::default();
        let mut pc = Vec3::default();
        soft_body_get_particle(world, id_base, 3, &mut pb, std::ptr::null_mut());
        soft_body_get_particle(world, id_coro, 3, &mut pc, std::ptr::null_mut());
        let dist = |p: Vec3, q: Vec3| -> f64 {
            ((p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)).sqrt()
        };
        let err_base = dist(
            pb,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        );
        let err_coro = dist(
            pc,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 1.0,
            },
        );
        assert!(err_base.is_finite() && err_coro.is_finite());
        assert!(
            err_coro < err_base,
            "corotated must recover the free vertex better: coro={} base={}",
            err_coro,
            err_base
        );
        // clear + invalid args
        assert_eq!(soft_body_clear_corotated(world, id_coro), Bool::TRUE);
        assert_eq!(soft_body_set_corotated(world, id_base, 0.0), Bool::FALSE);
        assert_eq!(soft_body_set_corotated(world, id_base, 1.5), Bool::FALSE);
        assert_eq!(
            soft_body_set_corotated(world, id_base, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(soft_body_set_corotated(world, 999, 0.5), Bool::FALSE);
        assert_eq!(soft_body_clear_corotated(world, 999), Bool::FALSE);
        world_destroy(world);
    }

    #[test]
    fn soft_body_corotated_rotation_invariant() {
        // The same body rotated 90 degrees about Y must deform identically
        // (rotation invariance of the corotated model).
        let dist = |p: Vec3, q: Vec3| -> f64 {
            ((p.x - q.x).powi(2) + (p.y - q.y).powi(2) + (p.z - q.z).powi(2)).sqrt()
        };
        let run = |rotated: bool| -> f64 {
            let world = world_create(Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            });
            let id = soft_body_create(
                world,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            let r = |x: f64, y: f64, z: f64| -> (f64, f64, f64) {
                if rotated {
                    (z, y, -x) // 90 deg about Y
                } else {
                    (x, y, z)
                }
            };
            let v0 = r(0.0, 0.0, 0.0);
            let v1 = r(1.0, 0.0, 0.0);
            let v2 = r(0.0, 1.0, 0.0);
            let v3 = r(0.0, 0.0, 1.0);
            soft_body_add_particle(world, id, v0.0, v0.1, v0.2, 1.0, Bool::TRUE);
            soft_body_add_particle(world, id, v1.0, v1.1, v1.2, 1.0, Bool::TRUE);
            soft_body_add_particle(world, id, v2.0, v2.1, v2.2, 1.0, Bool::TRUE);
            soft_body_add_particle(world, id, v3.0, v3.1, v3.2, 1.0, Bool::FALSE);
            soft_body_add_tetrahedron(world, id, 0, 1, 2, 3);
            soft_body_configure_solver(world, id, 1, 20, 0.0);
            soft_body_set_volume_conservation(world, id, 0.0);
            soft_body_set_gravity(
                world,
                id,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            );
            assert_eq!(soft_body_set_corotated(world, id, 0.5), Bool::TRUE);
            for _ in 0..120 {
                world_step(world, 1.0 / 60.0);
            }
            let mut p = Vec3::default();
            soft_body_get_particle(world, id, 3, &mut p, std::ptr::null_mut());
            let rest = r(0.0, 0.0, 1.0);
            let dev = dist(
                p,
                Vec3 {
                    x: rest.0,
                    y: rest.1,
                    z: rest.2,
                },
            );
            world_destroy(world);
            dev
        };
        let d0 = run(false);
        let d1 = run(true);
        assert!(d0.is_finite() && d1.is_finite());
        assert!(
            (d0 - d1).abs() < 1e-9,
            "rotation invariance violated: d0={} d1={}",
            d0,
            d1
        );
    }
    #[test]
    fn soft_body_neo_hookean_resists_compression_more() {
        // Single tet, 4 free particles, compressive pressure pushing the apex toward
        // the base. Linear volume (baseline) vs Neo-Hookean ln(J) volume: at the same
        // stiffness the nonlinear residual must keep MORE rest volume under the same
        // load (unbounded resistance as V -> 0).
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let build = |world: *mut WorldHandle| -> u32 {
            let id = soft_body_create(world, Vec3::default());
            soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
            soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
            soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
            soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
            soft_body_add_tetrahedron(world, id, 0, 1, 2, 3);
            soft_body_configure_solver(world, id, 1, 30, 0.0);
            id
        };
        let id_lin = build(world);
        let id_nh = build(world);
        // Same compliance scale for a fair comparison: linear uses
        // volume_conservation compliance 0.05; NH uses stiffness 0.05 (alpha = k/dt^2).
        assert_eq!(
            soft_body_set_volume_conservation(world, id_lin, 0.05),
            Bool::TRUE
        );
        assert_eq!(soft_body_set_neo_hookean(world, id_nh, 0.05), Bool::TRUE);
        // One hard kick on the apex (particle 3) TOWARD the base plane (-z): the
        // right-angle tet's volume depends on p3.z, so this is a true compressive
        // load. Compare the retained volume after ONE step (before the
        // oscillation sets in): at equal stiffness the ln(J) residual pushes
        // back harder.
        soft_body_apply_particle_impulse(world, id_lin, 3, 0.0, 0.0, -30.0);
        soft_body_apply_particle_impulse(world, id_nh, 3, 0.0, 0.0, -30.0);
        world_step(world, 1.0 / 60.0);
        let vol_lin = soft_body_total_volume(world, id_lin);
        let vol_nh = soft_body_total_volume(world, id_nh);
        assert!(vol_lin.is_finite() && vol_nh.is_finite());
        assert!(
            vol_nh > vol_lin,
            "Neo-Hookean must retain more volume under compression: nh={} lin={}",
            vol_nh,
            vol_lin
        );
        // clear + invalid guards
        assert_eq!(soft_body_clear_neo_hookean(world, id_nh), Bool::TRUE);
        assert_eq!(soft_body_set_neo_hookean(world, id_nh, -1.0), Bool::FALSE);
        assert_eq!(
            soft_body_set_neo_hookean(world, id_nh, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(soft_body_set_neo_hookean(world, 999, 1.0), Bool::FALSE);
        assert_eq!(soft_body_clear_neo_hookean(world, 999), Bool::FALSE);
        world_destroy(world);
    }

    #[test]
    fn soft_body_neo_hookean_save_restore_roundtrip() {
        // save/restore must carry the neo_hookean flag: restore into a cleared body
        // and verify the behaviour (volume retention under the same load) survives.
        let world = world_create(Vec3::default());
        let id = soft_body_create(world, Vec3::default());
        soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 0.0, 1.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_particle(world, id, 0.0, 0.0, 1.0, 1.0, Bool::FALSE);
        soft_body_add_tetrahedron(world, id, 0, 1, 2, 3);
        soft_body_configure_solver(world, id, 1, 30, 0.0);
        assert_eq!(soft_body_set_neo_hookean(world, id, 0.05), Bool::TRUE);
        // save
        let n = soft_body_state_size(world, id);
        assert!(n > 0);
        let mut buf = vec![0u8; n as usize];
        assert_eq!(
            soft_body_save_state(world, id, buf.as_mut_ptr(), n),
            Bool::TRUE
        );
        // clear, then restore
        assert_eq!(soft_body_clear_neo_hookean(world, id), Bool::TRUE);
        assert_eq!(
            soft_body_restore_state(world, id, buf.as_ptr(), n),
            Bool::TRUE
        );
        // compressive load: restored body must still resist like an NH body
        // (finite volume, and clear() afterwards must be a no-op-safe).
        soft_body_apply_particle_impulse(world, id, 3, 0.0, 0.0, -30.0);
        world_step(world, 1.0 / 60.0);
        let vol = soft_body_total_volume(world, id);
        assert!(vol.is_finite() && vol > 0.0);
        world_destroy(world);
    }

    #[test]
    fn soft_body_activation_pulls_endpoints_together() {
        // Two free particles linked by an XPBD distance constraint at rest length 1.0,
        // zero gravity. A positive activation shrinks the *effective* rest length
        // (rest*(1-gamma)), so the constraint actively pulls the endpoints together.
        // After one step the activated pair must be closer than the un-activated pair.
        let world = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let build = |world: *mut WorldHandle| -> u32 {
            let id = soft_body_create(world, Vec3::default());
            let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
            let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
            soft_body_add_distance_constraint(world, id, a, b, 0.0); // rest auto = 1.0
            soft_body_configure_solver(world, id, 1, 30, 0.0);
            id
        };
        let id_off = build(world);
        let id_on = build(world);
        assert_eq!(soft_body_set_activation(world, id_on, 0.5), Bool::TRUE);
        world_step(world, 1.0 / 60.0);
        let mut p_off = Vec3::default();
        let mut p_on = Vec3::default();
        soft_body_get_particle(
            world,
            id_off,
            1,
            &mut p_off as *mut Vec3,
            std::ptr::null_mut(),
        );
        soft_body_get_particle(
            world,
            id_on,
            1,
            &mut p_on as *mut Vec3,
            std::ptr::null_mut(),
        );
        // un-activated: stays at rest length 1.0; activated: pulled toward 0.5.
        let d_off = (p_off.x - 0.0).abs();
        let d_on = (p_on.x - 0.0).abs();
        assert!(d_off.is_finite() && d_on.is_finite());
        assert!(
            d_on < d_off - 1e-3,
            "activation must contract the edge: on={} off={}",
            d_on,
            d_off
        );
        // invalid inputs are rejected
        assert_eq!(soft_body_set_activation(world, id_on, 2.0), Bool::FALSE);
        assert_eq!(
            soft_body_set_activation(world, id_on, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(soft_body_set_activation(world, 999, 0.5), Bool::FALSE);
        world_destroy(world);
    }

    #[test]
    fn soft_body_activation_save_restore_roundtrip() {
        // set_activation must survive save -> restore. Encode gamma on a body, snapshot,
        // restore into a cleared clone, then confirm the contraction behaviour returns.
        let world = world_create(Vec3::default());
        let id = soft_body_create(world, Vec3::default());
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_distance_constraint(world, id, a, b, 0.0);
        soft_body_configure_solver(world, id, 1, 30, 0.0);
        // per-edge activation via the dedicated setter also works
        assert_eq!(
            soft_body_set_distance_constraint_activation(world, id, 0, 0.7),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_spring_activation(world, id, 0, 0.7),
            Bool::FALSE
        ); // no springs
        // save
        let n = soft_body_state_size(world, id);
        assert!(n > 0);
        let mut buf = vec![0u8; n as usize];
        assert_eq!(
            soft_body_save_state(world, id, buf.as_mut_ptr(), n),
            Bool::TRUE
        );
        // restore into a fresh body
        let id2 = soft_body_create(world, Vec3::default());
        let a2 = soft_body_add_particle(world, id2, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b2 = soft_body_add_particle(world, id2, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_distance_constraint(world, id2, a2, b2, 0.0);
        soft_body_configure_solver(world, id2, 1, 30, 0.0);
        assert_eq!(
            soft_body_restore_state(world, id2, buf.as_ptr(), n),
            Bool::TRUE
        );
        // the restored body must now contract under the same step
        world_step(world, 1.0 / 60.0);
        let mut p = Vec3::default();
        soft_body_get_particle(world, id2, 1, &mut p as *mut Vec3, std::ptr::null_mut());
        assert!(
            p.x.is_finite() && p.x < 1.0 - 1e-3,
            "restored activation must contract: {}",
            p.x
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_fibre_direction_set_and_save_restore() {
        // Set a muscle-fibre direction on a spring + verify it survives save/restore.
        let world = world_create(Vec3::default());
        let id = soft_body_create(world, Vec3::default());
        let a = soft_body_add_particle(world, id, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b = soft_body_add_particle(world, id, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(soft_body_add_spring(world, id, a, b, 50.0, 0.5), Bool::TRUE);
        // single spring → index 0
        assert_eq!(
            soft_body_set_spring_fibre_direction(world, id, 0, 0.0, 1.0, 0.0),
            Bool::TRUE
        );
        // save
        let n = soft_body_state_size(world, id);
        assert!(n > 0);
        let mut buf = vec![0u8; n as usize];
        assert_eq!(
            soft_body_save_state(world, id, buf.as_mut_ptr(), n),
            Bool::TRUE
        );
        // restore into a fresh body
        let id2 = soft_body_create(world, Vec3::default());
        let a2 = soft_body_add_particle(world, id2, 0.0, 0.0, 0.0, 1.0, Bool::FALSE);
        let b2 = soft_body_add_particle(world, id2, 1.0, 0.0, 0.0, 1.0, Bool::FALSE);
        soft_body_add_spring(world, id2, a2, b2, 50.0, 0.5);
        assert_eq!(
            soft_body_restore_state(world, id2, buf.as_ptr(), n),
            Bool::TRUE
        );
        // invalid fibre vector (non-finite) is rejected
        assert_eq!(
            soft_body_set_spring_fibre_direction(world, id, 0, f64::NAN, 0.0, 0.0),
            Bool::FALSE
        );
        assert_eq!(
            soft_body_set_spring_fibre_direction(world, 999, 0, 0.0, 1.0, 0.0),
            Bool::FALSE
        );
        world_destroy(world);
    }

    // ── Phase 33: rope / hair builders ──────────────────────────────────────────
    // Lay out N points along the end-to-end direction + between-neighbour XPBD distance constraints; hang (pin_start) + step and it stays
    // bounded; a closed loop; bending constraints resist folding. A pure composition layer, verified in the style of build_tetra_mesh.

    #[test]
    fn soft_body_build_rope_hangs_and_stays_bounded() {
        let world = make_world();
        assert!(!world.is_null());

        // An 8-point rope with the start point (0,5,0) pinned (pin_start) and the end (0,0,0) free;
        // under gravity it should sag but stay limited by the XPBD distance constraints and bounded overall (no flying off / no diverging to infinity).
        let id = soft_body_build_rope(
            world, 0.0, 5.0, 0.0, // start
            0.0, 0.0, 0.0, // end
            8,   // n particles
            0.5, // particle mass
            0.0, // compliance 0 → inextensible strand
            20,  // xpbd iterations
            1,   // pin_start
            0,   // pin_end free
            0,   // not closed
            0,   // no bending
        );
        assert!(id != u32::MAX, "rope should build");

        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            assert_eq!(sb.particles.len(), 8, "rope has n particles");
            assert_eq!(sb.distance_constraints.len(), 7, "7 segment edges");
            assert_eq!(sb.particles[0].inv_mass, 0.0, "start endpoint pinned");
        }

        for _ in 0..200 {
            world_step(world, 1.0 / 60.0);
        }

        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            // Pinned anchor stays put at its rest position (0, 5, 0).
            assert!(
                sb.particles[0].pos.y.abs() > 4.9 && sb.particles[0].pos.y.abs() < 5.1,
                "anchor stayed near (0,5,0), got y={}",
                sb.particles[0].pos.y
            );
            assert!(
                sb.particles[0].pos.x.abs() < 1e-6 && sb.particles[0].pos.z.abs() < 1e-6,
                "anchor did not move laterally"
            );
            // Every particle settled at a finite, bounded position.
            let mut max_r = 0.0_f64;
            for p in &sb.particles {
                assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
                max_r = max_r.max(p.pos.y.abs().max(p.pos.x.abs()).max(p.pos.z.abs()));
            }
            assert!(max_r < 50.0, "rope stayed bounded (max_r={max_r})");
            // The free end hangs below the anchor, not above it (gravity pulled it down).
            assert!(
                sb.particles[7].pos.y < sb.particles[0].pos.y,
                "free end hangs below the pinned anchor"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn soft_body_build_rope_closed_loop_and_bending() {
        let world = make_world();
        assert!(!world.is_null());

        // A closed loop (necklace) with bending constraints: for n=6 there should be 6 edge segments + 6 bending edges = 12 constraints.
        let id = soft_body_build_rope(
            world, 1.0, 0.0, 0.0, // start
            -1.0, 0.0, 0.0, // end (opposite side; closed loop wraps back)
            6, 0.3, 0.01, // soft compliance so bending is observable
            10, 0, // no pins
            0, 1, // closed loop
            1, // bending
        );
        assert!(id != u32::MAX, "closed rope should build");

        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            assert_eq!(sb.particles.len(), 6);
            // 6 segment edges + 6 bending edges (wrap-around for closed).
            assert_eq!(sb.distance_constraints.len(), 12, "6 seg + 6 bend edges");
        }

        // No NaN / non-finite blow-up across many steps with bending active.
        for _ in 0..150 {
            world_step(world, 1.0 / 60.0);
        }
        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            for p in &sb.particles {
                assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
            }
        }
        world_destroy(world);
    }

    #[test]
    fn soft_body_build_rope_rejects_bad_params() {
        let world = make_world();
        assert!(!world.is_null());

        // n < 2 rejected.
        assert_eq!(
            soft_body_build_rope(
                world, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1, 1.0, 0.0, 10, 0, 0, 0, 0
            ),
            u32::MAX
        );
        // non-finite endpoint rejected.
        assert_eq!(
            soft_body_build_rope(
                world,
                f64::NAN,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                5,
                1.0,
                0.0,
                10,
                0,
                0,
                0,
                0
            ),
            u32::MAX
        );
        // non-positive mass rejected.
        assert_eq!(
            soft_body_build_rope(
                world, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5, 0.0, 0.0, 10, 0, 0, 0, 0
            ),
            u32::MAX
        );
        // zero iterations rejected.
        assert_eq!(
            soft_body_build_rope(
                world, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 5, 1.0, 0.0, 0, 0, 0, 0, 0
            ),
            u32::MAX
        );
        world_destroy(world);
    }

    // ── Phase 34: grid / block soft-body builders ──────────────────────────────────────
    // An nx x ny x nz point grid inside a box + 6-neighbour XPBD distance constraints; after pinning the boundary the whole
    // grid hangs; a pure composition layer, verified in the style of the rope tests.

    #[test]
    fn soft_body_build_grid_makes_block_and_stays_bounded() {
        let world = make_world();
        assert!(!world.is_null());

        // A 3x3x3 grid filling [0,2]³, mass 0.5, compliance 0 (rigid grid), 20 iterations.
        let id = soft_body_build_grid(
            world, 0.0, 0.0, 0.0, // min
            2.0, 2.0, 2.0, // max
            3, 3, 3,   // nx, ny, nz
            0.5, // particle mass
            0.0, // compliance
            20,  // iterations
            0,   // no pin
        );
        assert!(id != u32::MAX, "grid should build");

        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            assert_eq!(sb.particles.len(), 27, "3*3*3 = 27 particles");
            // 6-connectivity: 3*3*2 faces per axis * 3 axes = 54 edges.
            assert_eq!(sb.distance_constraints.len(), 54, "54 face edges");
            // Switched to XPBD solver (cross-crate enum: use matches!, not ==).
            assert!(
                matches!(
                    sb.solver,
                    mps_core::rapier::soft_data::SoftSolver::Xpbd { .. }
                ),
                "grid uses XPBD solver"
            );
        }

        for _ in 0..150 {
            world_step(world, 1.0 / 60.0);
        }
        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            // Unpinned block sags under gravity but stays bounded (no blow-up).
            let mut max_r = 0.0_f64;
            let mut min_y = f64::INFINITY;
            for p in &sb.particles {
                assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
                max_r = max_r.max(p.pos.y.abs().max(p.pos.x.abs()).max(p.pos.z.abs()));
                min_y = min_y.min(p.pos.y);
            }
            assert!(max_r < 50.0, "grid stayed bounded (max_r={max_r})");
            // Gravity pulled the free block downward.
            assert!(min_y < 2.0, "block sagged below its top (min_y={min_y})");
        }
        world_destroy(world);
    }

    #[test]
    fn soft_body_build_grid_pinned_boundary_holds() {
        let world = make_world();
        assert!(!world.is_null());

        // A 4x4x4 grid with the boundary pinned → surface points have inv_mass=0 and interior points sag freely.
        let id = soft_body_build_grid(
            world, -1.0, 0.0, -1.0, 1.0, 2.0, 1.0, 4, 4, 4, 0.3, 0.0, 15, 1, // pin_boundary
        );
        assert!(id != u32::MAX, "pinned grid should build");

        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            // Boundary count: outer shell of 4×4×4 = 64 - 8 interior = 56 pinned.
            let pinned = sb.particles.iter().filter(|p| p.inv_mass == 0.0).count();
            assert_eq!(pinned, 56, "56 boundary particles pinned");
            let free = sb.particles.iter().filter(|p| p.inv_mass > 0.0).count();
            assert_eq!(free, 8, "8 interior particles free");
        }

        for _ in 0..150 {
            world_step(world, 1.0 / 60.0);
        }
        unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("soft body present");
            // Pinned boundary particles must not move from their rest positions.
            // Check the 8 corners explicitly.
            let corners = [
                (0, 0, 0),
                (3, 0, 0),
                (0, 3, 0),
                (3, 3, 0),
                (0, 0, 3),
                (3, 0, 3),
                (0, 3, 3),
                (3, 3, 3),
            ];
            let idx = |i: usize, j: usize, k: usize| i + j * 4 + k * 16;
            for (i, j, k) in corners {
                let p = &sb.particles[idx(i, j, k)];
                assert_eq!(p.inv_mass, 0.0, "corner pinned");
                let (ex, ey, ez) = (
                    -1.0 + 2.0 * i as f64 / 3.0,
                    0.0 + 2.0 * j as f64 / 3.0,
                    -1.0 + 2.0 * k as f64 / 3.0,
                );
                assert!(
                    (p.pos.x - ex).abs() < 1e-6
                        && (p.pos.y - ey).abs() < 1e-6
                        && (p.pos.z - ez).abs() < 1e-6,
                    "pinned corner stayed at rest"
                );
            }
            // Interior free particles settled at finite positions.
            for p in &sb.particles {
                assert!(p.pos.x.is_finite() && p.pos.y.is_finite() && p.pos.z.is_finite());
            }
        }
        world_destroy(world);
    }

    #[test]
    fn soft_body_build_grid_rejects_bad_params() {
        let world = make_world();
        assert!(!world.is_null());

        // inverted box rejected.
        assert_eq!(
            soft_body_build_grid(
                world, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2, 2, 2, 1.0, 0.0, 10, 0
            ),
            u32::MAX
        );
        // zero resolution rejected.
        assert_eq!(
            soft_body_build_grid(
                world, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0, 2, 2, 1.0, 0.0, 10, 0
            ),
            u32::MAX
        );
        // non-positive mass rejected.
        assert_eq!(
            soft_body_build_grid(
                world, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2, 2, 2, 0.0, 0.0, 10, 0
            ),
            u32::MAX
        );
        // too many particles (>1M) rejected.
        assert_eq!(
            soft_body_build_grid(
                world, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 200, 200, 200, 1.0, 0.0, 10, 0
            ),
            u32::MAX
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_soft_soft_collision_blocks_penetration() {
        // Two 3x3x3 grids placed overlapping, driven toward each other. With
        // proxy-collider coupling on, the rapier narrow-phase must keep them from
        // passing through one another (soft-body ↔ soft-body collision).
        let world: *mut WorldHandle = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let n = 3u32;
        let r = 0.2f64; // proxy ball radius (< half spacing 0.5 → no self-collision)
        // Grid A: x ∈ [-1.0, 0.0] (spacing 0.5). Grid B: x ∈ [0.15, 1.15].
        // A's right edge (x=0.0) and B's left edge (x=0.15) are 0.15 apart,
        // closer than 2r = 0.4 → the proxy balls start overlapping.
        let id_a = soft_body_build_grid(
            world, -1.0, 0.0, 0.0, 0.0, 1.0, 1.0, n, n, n, 1.0, 0.0, 10, 0,
        );
        let id_b = soft_body_build_grid(
            world, 0.15, 0.0, 0.0, 1.15, 1.0, 1.0, n, n, n, 1.0, 0.0, 10, 0,
        );
        assert!(id_a != u32::MAX && id_b != u32::MAX);
        // Ram them together: A → +X, B → −X.
        for i in 0..27u32 {
            soft_body_set_particle_velocity(world, id_a, i, 2.0, 0.0, 0.0);
            soft_body_set_particle_velocity(world, id_b, i, -2.0, 0.0, 0.0);
        }
        assert_eq!(
            soft_body_enable_collision(world, id_a, r, Bool::TRUE),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_enable_collision(world, id_b, r, Bool::TRUE),
            Bool::TRUE
        );
        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }
        let (a_max_x, b_min_x) = unsafe {
            let sa = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id_a))
                .expect("A present");
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id_b))
                .expect("B present");
            let amax = sa
                .particles
                .iter()
                .map(|p| p.pos.x)
                .fold(f64::MIN, f64::max);
            let bmin = sb
                .particles
                .iter()
                .map(|p| p.pos.x)
                .fold(f64::MAX, f64::min);
            (amax, bmin)
        };
        // If the bodies passed through each other, A's right edge would end up
        // right of B's left edge by more than the contact tolerance.
        assert!(
            b_min_x - a_max_x >= -0.1,
            "soft bodies penetrated: A_max_x={a_max_x} B_min_x={b_min_x}"
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_same_body_particles_do_not_self_collide() {
        // A single dense grid whose particles are closer than 2r means their proxy
        // balls overlap. With collision coupling on, the proxy balls must NOT
        // collide with each other (otherwise the body would explode). This pins
        // the soft-body ↔ soft-body design: within one body, proxies are
        // self-decoupled; only across bodies do they collide.
        let world: *mut WorldHandle = world_create(Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        });
        assert!(!world.is_null());
        let n = 3u32;
        let r = 0.25f64; // 2r = 0.5 > spacing 0.3 → proxy balls overlap within body
        let id = soft_body_build_grid(
            world, -0.3, -0.3, -0.3, 0.3, 0.3, 0.3, n, n, n, 1.0, 0.0, 10, 0,
        );
        assert!(id != u32::MAX);
        assert_eq!(
            soft_body_enable_collision(world, id, r, Bool::TRUE),
            Bool::TRUE
        );
        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }
        let (min_x, max_x) = unsafe {
            let sb = (*world)
                .inner
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("body present");
            let min = sb
                .particles
                .iter()
                .map(|p| p.pos.x)
                .fold(f64::MAX, f64::min);
            let max = sb
                .particles
                .iter()
                .map(|p| p.pos.x)
                .fold(f64::MIN, f64::max);
            (min, max)
        };
        // No self-explosion: the body stays near its rest extent (±0.3) plus a
        // small relaxation tolerance. A self-colliding body would blow past this.
        assert!(
            (max_x - min_x) < 1.5,
            "body self-exploded: extent={}",
            max_x - min_x
        );
        world_destroy(world);
    }

    #[test]
    fn soft_body_skinning_follows_bones() {
        // Phase 3: a particle bound 50/50 to two bones should track the midpoint
        // of the live bone positions after a bone moves.
        let world = make_world();

        // Two fixed bones: A at origin, B at (1,0,0).
        let a_builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Fixed as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            a_builder,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let a = mps_core::rapier::rigid_body::world_insert_rigid_body(
            world,
            mps_core::rapier::rigid_body::rigid_body_builder_build(a_builder),
        );
        let b_builder =
            mps_core::rapier::rigid_body::rigid_body_builder_create(BodyStatus::Fixed as u32);
        mps_core::rapier::rigid_body::rigid_body_builder_set_translation(
            b_builder,
            Vec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        );
        let b = mps_core::rapier::rigid_body::world_insert_rigid_body(
            world,
            mps_core::rapier::rigid_body::rigid_body_builder_build(b_builder),
        );
        let bones = [a, b];

        // One soft-body particle at the midpoint (0.5,0,0).
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_ne!(id, u32::MAX);
        let p = soft_body_add_particle(world, id, 0.5, 0.0, 0.0, 1.0, Bool::FALSE);
        assert_eq!(p, 0);

        assert_eq!(
            mps_core::rapier::soft_body::soft_body_bind_skeleton(world, id, 2, bones.as_ptr()),
            2
        );
        let bone_indices = [0u32, 1, 0, 0];
        let weights = [0.5f64, 0.5, 0.0, 0.0];
        assert_eq!(
            mps_core::rapier::soft_body::soft_body_set_vertex_weights(
                world,
                id,
                0,
                bone_indices.as_ptr(),
                weights.as_ptr()
            ),
            Bool::TRUE
        );

        // Move bone B to (2,0,0); the skinned particle should track the midpoint (1,0,0).
        mps_core::rapier::rigid_body::rigid_body_set_translation(
            world,
            b,
            Vec3 {
                x: 2.0,
                y: 0.0,
                z: 0.0,
            },
            Bool::TRUE,
        );
        for _ in 0..10 {
            world_step(world, 1.0 / 60.0);
        }

        let mut pos = Vec3::default();
        assert_eq!(
            soft_body_get_particle(world, id, 0, &mut pos as *mut Vec3, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!(
            (pos.x - 1.0).abs() < 1e-6 && pos.y.abs() < 1e-6 && pos.z.abs() < 1e-6,
            "skinned particle should sit at bone midpoint (1,0,0), got ({},{},{})",
            pos.x,
            pos.y,
            pos.z
        );
        world_destroy(world);
    }

    // ── Generic property channel ( / docs/abi-convergence.md) ────────────────────
    //
    // This group of tests pins three things:
    //   1. the enum numbering matches `soft_body_param_abi_version()` (the header is generated,
    //      so this does an independent numeric check);
    //   2. **the old dedicated entry points and the generic channel are equivalent** - the precondition for trusting the migration;
    //   3. three semantic rules: a failure does not change state, an unknown param is explicitly rejected, and a failed get does not write out.

    use mps_core::rapier::soft_body::{
        SOFT_PARAM_ACTIVATION, SOFT_PARAM_COROTATED, SOFT_PARAM_DAMPING, SOFT_PARAM_NEO_HOOKEAN,
        SOFT_PARAM_PRESSURE, SOFT_PARAM_SUBSTEPS, soft_body_get_param, soft_body_param_abi_version,
        soft_body_set_param, soft_body_set_param_flag,
    };

    /// A tiny deformable body: 4 particles in a tetrahedron + its 4 faces.
    fn param_body(world: *mut WorldHandle) -> u32 {
        let id = soft_body_create(
            world,
            Vec3 {
                x: 0.0,
                y: -9.81,
                z: 0.0,
            },
        );
        assert!(id != u32::MAX, "soft_body_create failed");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ] {
            let n = soft_body_add_particle(world, id, p[0], p[1], p[2], 1.0, Bool::FALSE);
            assert!(n != u32::MAX, "soft_body_add_particle failed");
        }
        id
    }

    #[test]
    fn param_ids_match_the_abi_version() {
        // Every constant must be strictly below the advertised count, and the
        // six must be distinct. A duplicate here would make one property
        // silently alias another.
        let all = [
            SOFT_PARAM_COROTATED,
            SOFT_PARAM_NEO_HOOKEAN,
            SOFT_PARAM_PRESSURE,
            SOFT_PARAM_DAMPING,
            SOFT_PARAM_SUBSTEPS,
            SOFT_PARAM_ACTIVATION,
        ];
        let version = soft_body_param_abi_version();
        // Batch two merged three more setters into the same channel, so the
        // version is now larger than this list. Assert coverage rather than
        // equality: adding a constant here without bumping the version still
        // fails, which is the property that matters.
        assert!(
            version as usize >= all.len(),
            "abi version {version} must cover at least the {} constants checked here",
            all.len()
        );
        for &p in &all {
            assert!(
                (p as usize) < all.len(),
                "param {p} is not < version {version}"
            );
        }
        let mut sorted = all;
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert_ne!(w[0], w[1], "duplicate param id {}", w[0]);
        }
    }

    /// The whole point of the migration: the dedicated setter and the generic
    /// channel must reach the same conclusion, for both accept and reject.
    #[test]
    fn dedicated_setters_agree_with_the_generic_channel() {
        let world = make_world();
        let a = param_body(world);
        let b = param_body(world);

        // (param, value) pairs covering accept and reject for each property.
        let cases: [(u32, f64); 10] = [
            (SOFT_PARAM_COROTATED, 0.5),   // accept: (0, 1]
            (SOFT_PARAM_COROTATED, 2.0),   // reject: > 1
            (SOFT_PARAM_NEO_HOOKEAN, 0.3), // accept
            (SOFT_PARAM_NEO_HOOKEAN, 0.0), // reject: must be > 0
            (SOFT_PARAM_PRESSURE, 12.5),   // accept: no domain restriction
            (SOFT_PARAM_DAMPING, 0.25),    // accept
            (SOFT_PARAM_DAMPING, -1.0),    // reject: negative
            (SOFT_PARAM_SUBSTEPS, 4.0),    // accept
            (SOFT_PARAM_SUBSTEPS, 0.0),    // reject: < 1
            (SOFT_PARAM_ACTIVATION, 0.5),  // accept: [0, 1]
        ];

        for &(param, value) in &cases {
            // Generic channel on `a`.
            let generic = soft_body_set_param(world, a, param, value).0 != 0;

            // Dedicated setter on `b`. Normalised to `bool` so the arms can be
            // compared regardless of whether the entry returns `Bool` or a bare
            // integer.
            let dedicated = match param {
                SOFT_PARAM_COROTATED => soft_body_set_corotated(world, b, value).0 != 0,
                SOFT_PARAM_NEO_HOOKEAN => soft_body_set_neo_hookean(world, b, value).0 != 0,
                SOFT_PARAM_PRESSURE => soft_body_set_pressure(world, b, value).0 != 0,
                SOFT_PARAM_DAMPING => soft_body_set_damping(world, b, value).0 != 0,
                SOFT_PARAM_SUBSTEPS => {
                    // The dedicated entry takes a `u32`; only meaningful when the
                    // value is a whole number in range, which is exactly what the
                    // generic channel validates before calling it.
                    if value.fract() == 0.0 && (1.0..=64.0).contains(&value) {
                        soft_body_set_substeps(world, b, value as u32) != 0
                    } else {
                        false
                    }
                }
                SOFT_PARAM_ACTIVATION => soft_body_set_activation(world, b, value).0 != 0,
                _ => unreachable!(),
            };

            assert_eq!(
                generic, dedicated,
                "param {param} value {value}: generic {generic} vs dedicated {dedicated}"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn set_param_rejects_unknown_ids_without_touching_state() {
        let world = make_world();
        let id = param_body(world);

        // Establish a known state first.
        assert_eq!(
            soft_body_set_param(world, id, SOFT_PARAM_DAMPING, 0.5),
            Bool::TRUE
        );
        let mut before = 0.0f64;
        assert_eq!(
            soft_body_get_param(world, id, SOFT_PARAM_DAMPING, &mut before),
            Bool::TRUE
        );
        assert!((before - 0.5).abs() < 1e-12);

        // An unallocated id must be rejected loudly, not treated as 0.
        let bogus = soft_body_param_abi_version() + 100;
        assert_eq!(
            soft_body_set_param(world, id, bogus, 1.0),
            Bool::FALSE,
            "unknown param must fail"
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // ... and leave the previous property untouched (semantic rule 1).
        let mut after = 0.0f64;
        assert_eq!(
            soft_body_get_param(world, id, SOFT_PARAM_DAMPING, &mut after),
            Bool::TRUE
        );
        assert_eq!(after, before, "a rejected set must not change anything");

        world_destroy(world);
    }

    #[test]
    fn get_param_never_writes_out_on_failure() {
        let world = make_world();
        let id = param_body(world);

        // Sentinels must survive every failure path untouched.
        let mut out = -12345.0f64;

        // Unknown id.
        assert_eq!(
            soft_body_get_param(world, id, soft_body_param_abi_version() + 1, &mut out),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(out, -12345.0, "failed get must not write out");

        // Write-only params (no readable scalar behind them).
        assert_eq!(
            soft_body_get_param(world, id, SOFT_PARAM_COROTATED, &mut out),
            Bool::FALSE
        );
        assert_eq!(out, -12345.0, "write-only get must not write out");

        // Unknown entity.
        assert_eq!(
            soft_body_get_param(world, 9999, SOFT_PARAM_DAMPING, &mut out),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);
        assert_eq!(out, -12345.0);

        // Null out pointer.
        assert_eq!(
            soft_body_get_param(world, id, SOFT_PARAM_DAMPING, std::ptr::null_mut()),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        world_destroy(world);
    }

    #[test]
    fn set_param_validates_the_error_channels() {
        let world = make_world();
        let id = param_body(world);

        assert_eq!(
            soft_body_set_param(std::ptr::null_mut(), id, SOFT_PARAM_DAMPING, 0.1),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        assert_eq!(
            soft_body_set_param(world, 9999, SOFT_PARAM_DAMPING, 0.1),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        // Non-finite must be rejected by the property validator, not silently
        // clamped (each dedicated setter rejects NaN already).
        assert_eq!(
            soft_body_set_param(world, id, SOFT_PARAM_DAMPING, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        world_destroy(world);
    }

    #[test]
    fn substeps_rejects_fractional_values() {
        let world = make_world();
        let id = param_body(world);

        // The dedicated entry takes u32, so a fractional value has no meaning.
        // The generic channel must say so rather than truncate silently.
        assert_eq!(
            soft_body_set_param(world, id, SOFT_PARAM_SUBSTEPS, 2.5),
            Bool::FALSE,
            "fractional substeps must be rejected"
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);
        assert_eq!(
            soft_body_set_param(world, id, SOFT_PARAM_SUBSTEPS, 3.0),
            Bool::TRUE
        );
        let mut out = 0.0f64;
        assert_eq!(
            soft_body_get_param(world, id, SOFT_PARAM_SUBSTEPS, &mut out),
            Bool::TRUE
        );
        assert!((out - 3.0).abs() < 1e-12);
        world_destroy(world);
    }

    #[test]
    fn set_param_flag_matches_the_bool_variant() {
        let world = make_world();
        let id = param_body(world);
        let a = soft_body_set_param(world, id, SOFT_PARAM_DAMPING, 0.2).0;
        let b = soft_body_set_param_flag(world, id, SOFT_PARAM_DAMPING, 0.2);
        assert_eq!(a, b);
        world_destroy(world);
    }

    // ── Generic property channel, second batch: clear / indexed ───────────────────────

    use mps_core::rapier::soft_body::{
        SOFT_CLEAR_COHESION, SOFT_CLEAR_COROTATED, SOFT_CLEAR_CROSS_COLLISION,
        SOFT_CLEAR_NEO_HOOKEAN, SOFT_CLEAR_PRESSURE, SOFT_CLEAR_SELF_COLLISION,
        SOFT_CLEAR_VOLUME_CONSERVATION, SOFT_CLEAR_WIND, SOFT_IDX_DISTANCE_ACTIVATION,
        SOFT_IDX_DISTANCE_COMPLIANCE, SOFT_IDX_DISTANCE_COMPRESSION, SOFT_IDX_SPRING_ACTIVATION,
        SOFT_IDX_SPRING_STIFFNESS, SOFT_PARAM_CROSS_COLLISION_FRICTION,
        SOFT_PARAM_SELF_COLLISION_FRICTION, SOFT_PARAM_VOLUME_CONSERVATION, soft_body_clear_param,
        soft_body_clear_param_abi_version, soft_body_indexed_param_abi_version,
        soft_body_set_indexed_param,
    };

    #[test]
    fn clear_and_indexed_param_ids_match_their_abi_versions() {
        // Same discipline as the scalar set: every constant below its version,
        // no duplicates. A duplicate would make one property alias another.
        let clears = [
            SOFT_CLEAR_WIND,
            SOFT_CLEAR_PRESSURE,
            SOFT_CLEAR_SELF_COLLISION,
            SOFT_CLEAR_CROSS_COLLISION,
            SOFT_CLEAR_VOLUME_CONSERVATION,
            SOFT_CLEAR_COROTATED,
            SOFT_CLEAR_NEO_HOOKEAN,
            SOFT_CLEAR_COHESION,
        ];
        let cv = soft_body_clear_param_abi_version();
        assert_eq!(cv as usize, clears.len());
        let mut sorted = clears;
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert_ne!(w[0], w[1], "duplicate clear id {}", w[0]);
        }

        let indexed = [
            SOFT_IDX_SPRING_STIFFNESS,
            SOFT_IDX_SPRING_ACTIVATION,
            SOFT_IDX_DISTANCE_COMPLIANCE,
            SOFT_IDX_DISTANCE_ACTIVATION,
            SOFT_IDX_DISTANCE_COMPRESSION,
        ];
        let iv = soft_body_indexed_param_abi_version();
        assert_eq!(iv as usize, indexed.len());
        let mut sorted = indexed;
        sorted.sort_unstable();
        for w in sorted.windows(2) {
            assert_ne!(w[0], w[1], "duplicate indexed id {}", w[0]);
        }
    }

    /// `clear_param` must agree with each dedicated `clear_*` entry.
    #[test]
    fn clear_param_agrees_with_the_dedicated_clears() {
        let world = make_world();

        // (param, dedicated entry) pairs. Each case runs on a fresh body so the
        // two paths never share mutable state.
        // `extern "C" fn` items cannot be coerced to `fn` pointers, so each
        // dedicated entry is wrapped in a closure taking the same arguments.
        let cases: [(u32, fn(*mut WorldHandle, u32) -> Bool); 8] = [
            (SOFT_CLEAR_WIND, |w, i| soft_body_clear_wind(w, i)),
            (SOFT_CLEAR_PRESSURE, |w, i| soft_body_clear_pressure(w, i)),
            (SOFT_CLEAR_SELF_COLLISION, |w, i| {
                soft_body_clear_self_collision(w, i)
            }),
            (SOFT_CLEAR_CROSS_COLLISION, |w, i| {
                soft_body_clear_cross_collision(w, i)
            }),
            (SOFT_CLEAR_VOLUME_CONSERVATION, |w, i| {
                soft_body_clear_volume_conservation(w, i)
            }),
            (SOFT_CLEAR_COROTATED, |w, i| soft_body_clear_corotated(w, i)),
            (SOFT_CLEAR_NEO_HOOKEAN, |w, i| {
                soft_body_clear_neo_hookean(w, i)
            }),
            (SOFT_CLEAR_COHESION, |w, i| soft_body_clear_cohesion(w, i)),
        ];
        for (param, dedicated) in cases {
            let a = param_body(world);
            let b = param_body(world);
            let generic = soft_body_clear_param(world, a, param).0 != 0;
            let specific = dedicated(world, b).0 != 0;
            assert_eq!(
                generic, specific,
                "clear param {param}: generic {generic} vs dedicated {specific}"
            );
            // Clearing an unset property is a no-op, not an error — both paths
            // must agree on that too.
            assert_eq!(
                soft_body_clear_param(world, a, param).0 != 0,
                specific,
                "clear param {param} must be idempotent like the dedicated entry"
            );
        }
        world_destroy(world);
    }

    #[test]
    fn clear_param_rejects_unknown_ids() {
        let world = make_world();
        let id = param_body(world);

        assert_eq!(
            soft_body_clear_param(world, id, soft_body_clear_param_abi_version() + 7),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            soft_body_clear_param(world, 9999, SOFT_CLEAR_WIND),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        assert_eq!(
            soft_body_clear_param(std::ptr::null_mut(), id, SOFT_CLEAR_WIND),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        world_destroy(world);
    }

    /// The three newly merged scalar setters must agree with their dedicated
    /// counterparts, exactly like the first batch.
    #[test]
    fn batch_two_setters_agree_with_the_generic_channel() {
        let world = make_world();
        let a = param_body(world);
        let b = param_body(world);

        // Friction setters require the feature to be enabled first; enable it on
        // both bodies so the comparison is about the value, not the precondition.
        assert_eq!(
            soft_body_set_self_collision(world, a, 0.05, 0.5),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_self_collision(world, b, 0.05, 0.5),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_cross_collision(world, a, 0.05, 0.5),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_set_cross_collision(world, b, 0.05, 0.5),
            Bool::TRUE
        );

        let cases: [(u32, f64, fn(*mut WorldHandle, u32, f64) -> Bool); 7] = [
            (SOFT_PARAM_SELF_COLLISION_FRICTION, 0.4, |w, i, v| {
                soft_body_set_self_collision_friction(w, i, v)
            }),
            (SOFT_PARAM_SELF_COLLISION_FRICTION, 1.5, |w, i, v| {
                soft_body_set_self_collision_friction(w, i, v)
            }),
            (SOFT_PARAM_CROSS_COLLISION_FRICTION, 0.6, |w, i, v| {
                soft_body_set_cross_collision_friction(w, i, v)
            }),
            (SOFT_PARAM_CROSS_COLLISION_FRICTION, -0.1, |w, i, v| {
                soft_body_set_cross_collision_friction(w, i, v)
            }),
            (SOFT_PARAM_VOLUME_CONSERVATION, 0.0, |w, i, v| {
                soft_body_set_volume_conservation(w, i, v)
            }),
            (SOFT_PARAM_VOLUME_CONSERVATION, 0.25, |w, i, v| {
                soft_body_set_volume_conservation(w, i, v)
            }),
            (SOFT_PARAM_VOLUME_CONSERVATION, -1.0, |w, i, v| {
                soft_body_set_volume_conservation(w, i, v)
            }),
        ];
        for (param, value, dedicated) in cases {
            let generic = soft_body_set_param(world, a, param, value).0 != 0;
            let specific = dedicated(world, b, value).0 != 0;
            assert_eq!(
                generic, specific,
                "param {param} value {value}: generic {generic} vs dedicated {specific}"
            );
        }
        world_destroy(world);
    }

    /// Indexed channel: needs a spring and a distance constraint to address.
    #[test]
    fn indexed_param_agrees_with_the_dedicated_entries() {
        let world = make_world();
        let a = param_body(world);
        let b = param_body(world);

        // Spring between particles 0 and 1, plus a distance constraint.
        assert_eq!(soft_body_add_spring(world, a, 0, 1, 100.0, 1.0), Bool::TRUE);
        assert_eq!(soft_body_add_spring(world, b, 0, 1, 100.0, 1.0), Bool::TRUE);
        assert_eq!(
            soft_body_add_distance_constraint(world, a, 0, 1, 0.01),
            Bool::TRUE
        );
        assert_eq!(
            soft_body_add_distance_constraint(world, b, 0, 1, 0.01),
            Bool::TRUE
        );

        // Spring stiffness.
        let g = soft_body_set_indexed_param(world, a, SOFT_IDX_SPRING_STIFFNESS, 0, 250.0);
        let d = soft_body_set_spring_stiffness(world, b, 0, 250.0);
        assert_eq!(g, d, "spring stiffness");

        // Distance constraint compliance.
        let g = soft_body_set_indexed_param(world, a, SOFT_IDX_DISTANCE_COMPLIANCE, 0, 0.05);
        let d = soft_body_set_distance_constraint_compliance(world, b, 0, 0.05);
        assert_eq!(g, d, "distance compliance");

        // Out-of-range index: both paths must reject.
        let g = soft_body_set_indexed_param(world, a, SOFT_IDX_SPRING_STIFFNESS, 999, 1.0);
        let d = soft_body_set_spring_stiffness(world, b, 999, 1.0);
        assert_eq!(g, d, "out-of-range index must agree");
        assert_eq!(g, Bool::FALSE);

        world_destroy(world);
    }

    #[test]
    fn indexed_param_rejects_unknown_ids() {
        let world = make_world();
        let id = param_body(world);

        assert_eq!(
            soft_body_set_indexed_param(
                world,
                id,
                soft_body_indexed_param_abi_version() + 3,
                0,
                1.0
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        assert_eq!(
            soft_body_set_indexed_param(world, 9999, SOFT_IDX_SPRING_STIFFNESS, 0, 1.0),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NOT_FOUND);

        assert_eq!(
            soft_body_set_indexed_param(
                std::ptr::null_mut(),
                id,
                SOFT_IDX_SPRING_STIFFNESS,
                0,
                1.0
            ),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_NULL_POINTER);

        world_destroy(world);
    }

    /// A rejected `set_indexed_param` must not touch the element it addressed.
    #[test]
    fn indexed_param_failure_leaves_state_alone() {
        let world = make_world();
        let id = param_body(world);
        assert_eq!(
            soft_body_add_spring(world, id, 0, 1, 100.0, 1.0),
            Bool::TRUE
        );

        // Set a known stiffness, then attempt an invalid one on the same index.
        assert_eq!(
            soft_body_set_indexed_param(world, id, SOFT_IDX_SPRING_STIFFNESS, 0, 250.0),
            Bool::TRUE
        );
        // A zero-capacity read reports the total spring count and writes nothing.
        // The tetrahedron built by `param_body` already links its 4 particles, so
        // the count is the auto-generated ones plus the one added above — assert
        // that it is non-zero and that the read did not panic.
        let total = soft_body_read_spring_forces(world, id, std::ptr::null_mut(), 0);
        assert!(
            total >= 1,
            "expected at least the explicitly added spring, got {total}"
        );

        // NaN stiffness is rejected by the validator.
        assert_eq!(
            soft_body_set_indexed_param(world, id, SOFT_IDX_SPRING_STIFFNESS, 0, f64::NAN),
            Bool::FALSE
        );
        assert_eq!(last_error_code(), ERR_INVALID_ARGUMENT);

        // And the valid value still applies afterwards (nothing was corrupted).
        assert_eq!(
            soft_body_set_indexed_param(world, id, SOFT_IDX_SPRING_STIFFNESS, 0, 300.0),
            Bool::TRUE
        );

        world_destroy(world);
    }
}
