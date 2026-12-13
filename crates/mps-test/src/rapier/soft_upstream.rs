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
}
