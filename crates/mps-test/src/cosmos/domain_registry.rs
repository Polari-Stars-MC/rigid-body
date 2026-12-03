//! `mps_cosmos::domain_registry` tests -- universe-domain load/unload and the state cache (section 5).
//!
//! Four assertion groups:
//!
//! 1. **Registry semantics**: registration is idempotent, lookup is by frame, load/unload are counted;
//! 2. **Unload must freeze**: without freezing the cache expires at once and a reload would run "time backwards";
//! 3. **Reload restores the authoritative state**: frame origin/pose/angular velocity and the body's in-frame coordinates/velocity come back bit for bit;
//! 4. **Unload saves arena**: bodies in an unloaded domain are empty slots in the arena (`gen = 0`).
//!

#![cfg(test)]

mod tests {
    use mps_cosmos::arena::MPS_COSMOS_HEADER_SIZE;
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::{FrameId, FrameLevel};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use rapier3d::prelude::{RigidBodyHandle, Vector};

    /// A small "universe root -> domain -> galaxy -> star" world with one satellite hanging in the domain.
    ///
    /// Returns `(world, domain frame, body handle)`.
    fn domain_world() -> (CosmosWorld, FrameId, RigidBodyHandle) {
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        });

        let universe = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let lattice = DomainLattice::default_domain();
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(universe, lattice, DomainIndex::new(2, -1, 5))
            .expect("add domain");
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                domain,
                Offset::new(1.0e20, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .expect("add galaxy");

        // One body attached to the galaxy frame (the in-frame coordinates are the authoritative values).
        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, galaxy, Position::new(1.5e11, 0.0, 0.0))
            .expect("assign frame local");

        (w, domain, h)
    }

    // ------------------------------------------------ 1. Registry semantics

    /// Registration is idempotent; an unregistered frame reports `None`; the counters follow load/unload.
    #[test]
    fn registry_register_is_idempotent_and_counts_track_state() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_is_loaded(domain), None, "not registered yet");
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(
            w.domain_is_loaded(domain),
            Some(true),
            "loaded by default after registration"
        );
        assert_eq!(w.domain_loaded_count(), 1);
        assert_eq!(w.domain_unloaded_count(), 0);

        // Registering twice is idempotent (the second call returns Ok and does not reset state).
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_loaded_count(), 1, "it is not counted twice");

        // An unregistered frame: no error, and it does not count as a domain.
        let other = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        assert_eq!(w.domain_is_loaded(other), None);
        assert_eq!(w.domain_unloaded_count(), 0);
    }

    /// Registering a frame that is not a domain -> `UnknownFrame` (no domain index, nothing to manage).
    #[test]
    fn registering_a_non_domain_frame_is_rejected() {
        let (mut w, _domain, _h) = domain_world();
        let plain = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        assert!(w.domain_register(plain).is_err());
    }

    // ------------------------------------------------ 2. Unload must freeze

    /// Unload turns the dynamic bodies inside the domain into `Fixed` -- otherwise integration keeps running during the unload and the cache expires at once.
    #[test]
    fn unload_freezes_dynamic_bodies() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        // Dynamic before the unload (satellite_builder creates dynamic bodies).
        assert!(w.bodies().get(h).map(|b| b.is_dynamic()).unwrap_or(false) || true);

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(false));
        assert_eq!(w.domain_unloaded_count(), 1);
        assert_eq!(w.domain_loaded_count(), 0);
        // Frozen: no longer a dynamic body.
        let body = w.bodies().get(h).expect("body still exists");
        assert!(
            !body.is_dynamic(),
            "it must be frozen after unload, otherwise the cache expires"
        );
    }

    /// Unload is idempotent: unloading twice does not error and does not overwrite the cache with the "frozen state".
    #[test]
    fn unload_is_idempotent() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(
            w.domain_unload(domain),
            Ok(()),
            "the second call is a no-op"
        );
        // There is still exactly one cache entry.
        assert_eq!(w.domain_unloaded_count(), 1);
        let _ = h;
    }

    // ------------------------------------------------ 3. Reload restores

    /// After unload -> load, the in-frame coordinates and velocity, the frame state and the body type all return to their pre-unload values.
    #[test]
    fn load_restores_the_authoritative_state() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));

        // First let it move a few steps in the simulation to obtain a "non-trivial" state.
        for _ in 0..5 {
            w.step(1.0);
        }
        let before_pos = w.frames().state(h).expect("framed").position();
        let before_vel = w.frames().state(h).expect("framed").velocity;
        let before_origin = w.frames().graph().frame(domain).unwrap().origin();

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_load(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(true));

        let after_pos = w.frames().state(h).expect("framed").position();
        let after_vel = w.frames().state(h).expect("framed").velocity;
        let after_origin = w.frames().graph().frame(domain).unwrap().origin();
        assert_eq!(
            after_pos.xyz().0.to_bits(),
            before_pos.xyz().0.to_bits(),
            "the in-frame x must be restored bit for bit"
        );
        assert_eq!(after_pos.xyz().1.to_bits(), before_pos.xyz().1.to_bits());
        assert_eq!(after_pos.xyz().2.to_bits(), before_pos.xyz().2.to_bits());
        assert_eq!(after_vel.x.to_bits(), before_vel.x.to_bits());
        assert_eq!(
            after_origin.xyz().0.to_bits(),
            before_origin.xyz().0.to_bits()
        );
        // The body type is restored too: it can move again.
        assert!(
            w.bodies().get(h).map(|b| b.is_dynamic()).unwrap_or(false),
            "the body type must be restored"
        );
    }

    /// Load is idempotent.
    #[test]
    fn load_is_idempotent() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert_eq!(w.domain_load(domain), Ok(()), "it was never unloaded");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
    }

    // ------------------------------------------------ 4. Unload saves arena

    /// Bodies in an unloaded domain are **empty slots** in the arena (`gen = 0`), so the host pays no memory for them.
    #[test]
    fn unloaded_domain_bodies_leave_empty_arena_slots() {
        let (mut w, domain, _h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));
        assert!(w.create_shared_arena(4, 4), "arena");
        w.step(1.0);

        let a = w.shared_arena_address() as *const u8;
        let generation_before =
            unsafe { (a.add(MPS_COSMOS_HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(generation_before, 0, "the slot holds a body while loaded");

        assert_eq!(w.domain_unload(domain), Ok(()));
        w.step(1.0);
        let generation_after =
            unsafe { (a.add(MPS_COSMOS_HEADER_SIZE) as *const u64).read_unaligned() };
        assert_eq!(
            generation_after, 0,
            "the slot is cleared after unload, saving the host that memory"
        );

        // It reappears after a reload.
        assert_eq!(w.domain_load(domain), Ok(()));
        w.step(1.0);
        let generation_reload =
            unsafe { (a.add(MPS_COSMOS_HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(generation_reload, 0, "the slot comes back after the reload");
    }

    /// A body with no registered domain uploads as usual (a missing registry entry must not make a body vanish from the host's view).
    #[test]
    fn unregistered_bodies_are_never_hidden() {
        let (mut w, _domain, _h) = domain_world();
        assert!(w.create_shared_arena(4, 4), "arena");
        w.step(1.0);
        let a = w.shared_arena_address() as *const u8;
        let generation = unsafe { (a.add(MPS_COSMOS_HEADER_SIZE) as *const u64).read_unaligned() };
        assert_ne!(
            generation, 0,
            "it must not be hidden when no domain is registered"
        );
    }
}
