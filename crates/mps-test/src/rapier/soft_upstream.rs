//! Integration tests for the official `SoftBody` backend (`soft_body_set_backend`).
//!
//! These tests go through the C ABI only: the authorization interface is unchanged and only the solver backend is switched to rapier v0.36's official soft body,
//! verifying that the "same API, different solver" migration path works end to end.

#[cfg(test)]
mod tests {
    use mps_core::rapier::error::{ERR_UNSUPPORTED, last_error_code};
    use mps_core::rapier::ffi::{Bool, Vec3, WorldHandle};
    use mps_core::rapier::soft_body::{
        soft_body_build_rope, soft_body_kinetic_energy, soft_body_particle_count,
        soft_body_read_particles, soft_body_set_backend, soft_body_set_gravity,
    };
    use mps_core::rapier::world::{world_create, world_destroy, world_step};

    fn make_world() -> *mut WorldHandle {
        world_create(Vec3 {
            x: 0.0,
            y: -9.81,
            z: 0.0,
        })
    }

    /// A rope hanging from its first particle: the official solver must keep it
    /// finite and let it sag under gravity.
    #[test]
    fn upstream_backend_steps_a_rope() {
        let world = make_world();
        assert!(!world.is_null());

        assert_eq!(
            soft_body_set_backend(world, 1),
            Bool::TRUE,
            "mode 1 must select the official backend"
        );

        // An 8-particle rope from (0,0,0) to (0,3,0), pinned at the start. This entry
        // point creates the body itself and returns its id.
        let id = soft_body_build_rope(
            world, 0.0, 0.0, 0.0, 0.0, 3.0, 0.0, 8, 1.0, 1.0e-6, 8, 1, 0, 0, 0,
        );
        assert_ne!(id, u32::MAX, "rope creation must succeed");

        // `soft_body_build_rope` creates its body with zero gravity, so give it -9.81
        // explicitly: that is the driver the sag below is about.
        assert_eq!(
            soft_body_set_gravity(
                world,
                id,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            ),
            Bool::TRUE,
            "gravity must be accepted"
        );

        let count = soft_body_particle_count(world, id);
        assert_eq!(count, 8, "the rope must keep its particles");

        for _ in 0..120 {
            world_step(world, 1.0 / 60.0);
        }

        let mut positions = vec![
            Vec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            count as usize
        ];
        let mut inv_masses = vec![0.0f64; count as usize];
        let written = soft_body_read_particles(
            world,
            id,
            positions.as_mut_ptr(),
            inv_masses.as_mut_ptr(),
            count,
        );
        assert_eq!(written, count, "all particles must be readable");

        for p in &positions {
            assert!(
                p.x.is_finite() && p.y.is_finite() && p.z.is_finite(),
                "official backend produced a non-finite particle: {p:?}"
            );
        }
        // The pinned end stays put; the free end sagged away from its start.
        assert!(
            positions[0].y.abs() < 1.0e-2,
            "pinned end must not move, got {:?}",
            positions[0]
        );
        assert!(
            positions[7].y < 3.0,
            "free end should sag, got y = {}",
            positions[7].y
        );

        let energy = soft_body_kinetic_energy(world, id);
        assert!(
            energy.is_finite() && energy >= 0.0,
            "kinetic energy must be finite and non-negative, got {energy}"
        );

        world_destroy(world);
    }

    #[test]
    fn unsupported_or_unknown_backend_mode_is_rejected() {
        let world = make_world();
        assert!(!world.is_null());
        assert_eq!(
            soft_body_set_backend(world, 0),
            Bool::FALSE,
            "the fork backend must not claim to be active until world_step integrates it"
        );
        assert_eq!(last_error_code(), ERR_UNSUPPORTED);
        assert_eq!(
            soft_body_set_backend(world, 7),
            Bool::FALSE,
            "unknown backend modes are invalid"
        );
        world_destroy(world);
    }

    /// The mirror decides "rebuild?" from the authority body's topology revision
    /// instead of re-hashing the rest pose, particles and index arrays every
    /// step. The revision must stay put across plain frames, move on a topology
    /// edit, and that edit must really rebuild the mirror (a particle added after
    /// the first step is only simulated once the mirror includes it).
    #[test]
    fn topology_revision_drives_rebuilds_without_per_step_hashing() {
        use mps_core::rapier::soft_body::{soft_body_add_particle, soft_body_get_particle};
        use mps_core::rapier::soft_data::SoftBodyId;

        let world = make_world();
        assert!(!world.is_null());
        assert_eq!(soft_body_set_backend(world, 1), Bool::TRUE);

        let id = soft_body_build_rope(
            world, 0.0, 0.0, 0.0, 0.0, 3.0, 0.0, 8, 1.0, 1.0e-6, 8, 1, 0, 0, 0,
        );
        assert_ne!(id, u32::MAX, "rope creation must succeed");
        assert_eq!(
            soft_body_set_gravity(
                world,
                id,
                Vec3 {
                    x: 0.0,
                    y: -9.81,
                    z: 0.0,
                },
            ),
            Bool::TRUE
        );

        let revision = || {
            unsafe { &(*world).inner }
                .soft_bodies
                .get(SoftBodyId(id))
                .expect("the rope must stay in the authority set")
                .topology_revision
        };

        let built_at = revision();
        for _ in 0..8 {
            world_step(world, 1.0 / 60.0);
        }
        // Let any first-step teardown of the official mirror land, then the
        // revision must stay put for as long as the topology does not change.
        let stable_at = revision();
        for _ in 0..16 {
            world_step(world, 1.0 / 60.0);
        }
        assert_eq!(
            revision(),
            stable_at,
            "stepping must not touch the topology revision: that is what lets prepare skip the hash"
        );

        // A particle added after the build is part of the topology now. It hangs
        // far above the rope, so only a rebuilt mirror can simulate it.
        let particle = soft_body_add_particle(world, id, 5.0, 10.0, 0.0, 1.0, Bool::FALSE);
        assert_ne!(particle, u32::MAX, "adding a particle must succeed");
        let edited_at = revision();
        assert!(
            edited_at != stable_at && edited_at > built_at,
            "a topology edit must bump the revision (monotonic): {edited_at} vs {stable_at}/{built_at}"
        );

        for _ in 0..60 {
            world_step(world, 1.0 / 60.0);
        }
        let mut pos = Vec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        assert_eq!(
            soft_body_get_particle(world, id, particle, &mut pos, std::ptr::null_mut()),
            Bool::TRUE
        );
        assert!(
            pos.y < 9.0,
            "the added particle must be simulated by the rebuilt mirror, got y = {}",
            pos.y
        );
        assert_eq!(
            revision(),
            edited_at,
            "the frames after the rebuild must not bump the revision again"
        );

        world_destroy(world);
    }

    /// An official tear piece becomes an authoritative body: the mirror conversion
    /// copies the piece's particles, edges, cells and boundary, keeps the template's
    /// material, and resets the per-fragment topology fields.
    #[test]
    fn fork_from_upstream_converts_an_official_tear_piece() {
        use mps_core::rapier::soft_data::{
            CohesionParams, PlasticityParams, SelfCollisionParams, SkinBinding, SoftBody,
            SoftSolver, TearCriterion, VertexSkin,
        };
        use mps_core::rapier::soft_upstream::fork_from_upstream;
        use rapier3d::math::Vector;
        use rapier3d::prelude::{SoftBody as UpstreamSoftBody, SoftBodyBuilder};
        use std::collections::HashMap;

        let mut template = SoftBody::new(Vector::new(0.0, -9.81, 0.0));
        template.solver = SoftSolver::Xpbd {
            iterations: 6,
            compliance: 1.0e-5,
        };
        template.damping = 0.25;
        template.pressure = Some(4.0);
        template.plasticity = Some(PlasticityParams {
            yield_strain: 0.1,
            creep: 0.5,
        });
        template.corotated = Some(0.5);
        template.neo_hookean = Some(0.25);
        template.cohesion = Some(CohesionParams {
            radius: 0.2,
            stiffness: 0.0,
            break_distance: 0.5,
        });
        template.tear = Some(TearCriterion::Strain(0.5));
        template.self_collision = Some(SelfCollisionParams {
            radius: 0.1,
            stiffness: 0.0,
            friction: Some(0.3),
        });
        template.cross_collision = Some(SelfCollisionParams {
            radius: 0.1,
            stiffness: 0.0,
            friction: Some(0.2),
        });
        template.skin = Some(SkinBinding {
            bones: Vec::new(),
            bind_translation: Vec::new(),
            bind_rotation: Vec::new(),
            vertices: HashMap::from([(
                0,
                VertexSkin {
                    bone_idx: [0; 4],
                    weight: [0.0; 4],
                    local: [Vector::ZERO; 4],
                },
            )]),
        });
        template.skin_targets = vec![Vector::new(9.0, 9.0, 9.0); 8];
        template.rest_positions = vec![Vector::ZERO; 8];
        template.tetra_rest_shapes = vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]];
        let template_revision = template.topology_revision;

        let positions = vec![
            Vector::new(0.0, 0.0, 0.0),
            Vector::new(1.0, 0.0, 0.0),
            Vector::new(0.0, 1.0, 0.0),
            Vector::new(0.0, 0.0, 1.0),
        ];
        let mut sim: UpstreamSoftBody = SoftBodyBuilder::new(positions.clone())
            .mass(8.0)
            .cells(vec![[0, 1, 2, 3]])
            .into();
        let velocities = [
            Vector::new(0.1, 0.0, 0.0),
            Vector::new(0.0, 0.2, 0.0),
            Vector::new(0.0, 0.0, 0.3),
            Vector::new(-0.1, 0.0, 0.0),
        ];
        for (i, v) in velocities.iter().enumerate() {
            sim.set_particle_velocity(i, *v);
        }
        let edges: Vec<(usize, usize, f64)> = sim
            .edges()
            .iter()
            .map(|e| {
                (
                    e.vertices[0] as usize,
                    e.vertices[1] as usize,
                    e.rest_length,
                )
            })
            .collect();
        let cells: Vec<([u32; 4], f64)> = sim
            .cells()
            .iter()
            .map(|c| (c.vertices, c.rest_volume))
            .collect();
        let boundary: Vec<[u32; 3]> = sim.boundary().to_vec();

        let fragment = fork_from_upstream(&sim, &template);

        assert_eq!(fragment.particles.len(), positions.len());
        for (i, p) in fragment.particles.iter().enumerate() {
            assert_eq!(p.pos, positions[i], "particle {i} position must be copied");
            assert_eq!(p.vel, velocities[i], "particle {i} velocity must be copied");
            // 8 kg split over 4 particles gives 2 kg per particle.
            assert!(
                (p.mass() - 2.0).abs() < 1.0e-9,
                "particle {i} mass must be equally split, got {}",
                p.mass()
            );
            assert!(p.bound_body.is_none(), "the piece starts unbound");
        }
        assert_eq!(
            fragment.rest_positions, positions,
            "the rest pose must follow the fragment's current pose"
        );

        assert!(
            fragment.springs.is_empty(),
            "edges become distance constraints"
        );
        assert_eq!(fragment.distance_constraints.len(), edges.len());
        for (c, &(a, b, rest)) in fragment.distance_constraints.iter().zip(&edges) {
            assert_eq!((c.a, c.b), (a, b));
            assert_eq!(c.rest, rest, "the upstream rest length is authoritative");
            assert_eq!(c.compliance, 1.0e-6);
            assert_eq!(c.compression, 1.0e-6);
            assert_eq!(c.activation, 0.0);
            assert!(c.fibre.is_none());
        }

        assert_eq!(fragment.tetrahedra.len(), cells.len());
        assert_eq!(fragment.tetra_rest_volumes.len(), cells.len());
        for ((tet, volume), &(cell, rest_volume)) in fragment
            .tetrahedra
            .iter()
            .zip(fragment.tetra_rest_volumes.iter())
            .zip(&cells)
        {
            assert_eq!(*tet, cell);
            assert_eq!(*volume, rest_volume);
        }
        assert_eq!(fragment.triangles, boundary);

        assert!(matches!(fragment.solver, SoftSolver::Xpbd { .. }));
        assert!(
            fragment.tetra_rest_shapes.is_empty(),
            "stale rest shapes from the template must be cleared"
        );
        assert!(
            fragment.skin.is_none(),
            "template skin indices do not fit the piece"
        );
        assert!(fragment.skin_targets.is_empty());
        assert!(fragment.tear.is_none());
        assert!(fragment.self_collision.is_none());
        assert!(fragment.cross_collision.is_none());

        // Material fields stay on the fragment.
        assert_eq!(fragment.gravity, template.gravity);
        assert_eq!(fragment.damping, template.damping);
        assert_eq!(fragment.pressure, template.pressure);
        assert_eq!(
            fragment.plasticity.unwrap().yield_strain,
            template.plasticity.unwrap().yield_strain
        );
        assert_eq!(
            fragment.plasticity.unwrap().creep,
            template.plasticity.unwrap().creep
        );
        assert_eq!(fragment.corotated, template.corotated);
        assert_eq!(fragment.neo_hookean, template.neo_hookean);
        assert_eq!(
            fragment.cohesion.unwrap().break_distance,
            template.cohesion.unwrap().break_distance
        );
        assert!(
            fragment.topology_revision != template_revision,
            "the fragment is a new topology and must get a fresh revision"
        );
    }
}
