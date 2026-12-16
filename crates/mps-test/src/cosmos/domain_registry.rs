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
    use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};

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
        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1)
            .angvel(Vector::new(-0.75, 1.25, 2.5));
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
        assert_eq!(
            w.bodies().get(h).map(|b| b.body_type()),
            Some(RigidBodyType::Dynamic)
        );
        let body = w.bodies().get(h).expect("body exists");
        assert_ne!(
            body.linvel(),
            Vector::ZERO,
            "fixture must start with linear motion"
        );
        assert_ne!(body.angvel(), Vector::ZERO, "fixture must start with spin");
        let frozen_position = w.frames().state(h).unwrap().position();

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(false));
        assert_eq!(w.domain_unloaded_count(), 1);
        assert_eq!(w.domain_loaded_count(), 0);
        // Frozen: no longer a dynamic body.
        {
            let body = w.bodies().get(h).expect("body still exists");
            assert_eq!(
                body.body_type(),
                RigidBodyType::Fixed,
                "it must be frozen after unload, otherwise the cache expires"
            );
            assert_eq!(
                body.linvel(),
                Vector::ZERO,
                "freezing clears linear velocity"
            );
            assert_eq!(
                body.angvel(),
                Vector::ZERO,
                "freezing clears angular velocity"
            );
        }
        w.step(1.0);
        let body = w
            .bodies()
            .get(h)
            .expect("body remains after stepping unloaded world");
        assert_eq!(body.body_type(), RigidBodyType::Fixed);
        assert_eq!(
            w.frames().state(h).unwrap().position(),
            frozen_position,
            "unloaded body must not advance"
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

    /// Body declarations are part of the archived domain state and must be frozen with the frame
    /// and body cache while the subtree is unloaded.
    #[test]
    fn frozen_domain_rejects_body_class_changes() {
        use mps_cosmos::body_role::BodyClass;

        let (mut w, domain, body) = domain_world();
        let original = BodyClass::Star { system: domain };
        let attempted = BodyClass::Satellite { primary: domain };
        w.set_body_class(body, original).expect("body exists");
        w.domain_register(domain).expect("register domain");
        w.domain_unload(domain).expect("unload domain");

        assert!(
            w.set_body_class(body, attempted).is_err(),
            "class updates in frozen domains must report refusal"
        );
        w.clear_body_class(body);
        assert_eq!(
            w.body_class(body),
            Some(original),
            "set/clear must not mutate declarations in a frozen subtree"
        );
        let archive = w
            .build_domain_archive(domain)
            .expect("frozen domain can still be archived");
        assert_eq!(archive.bodies[0].class, Some(original));
    }

    /// An outer domain cache can contain a duplicate frozen snapshot of a nested domain, but the
    /// nested cache remains authoritative for the body's pre-unload type and velocities.
    #[test]
    fn outer_archive_uses_nested_domain_cache_state() {
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            ..Default::default()
        });
        let universe = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let lattice = DomainLattice::default_domain();
        let outer = w
            .frames_mut()
            .graph_mut()
            .add_domain(universe, lattice, DomainIndex::new(1, 0, 0))
            .expect("outer domain");
        // Domain-level frames cannot be adjacent in the ordered hierarchy, but registered
        // domains may still be nested under an ordinary frame carrying domain metadata.
        let inner = w
            .frames_mut()
            .graph_mut()
            .add_child(outer, Offset::ZERO, None)
            .expect("inner domain frame");
        assert!(
            w.frames_mut()
                .graph_mut()
                .set_domain(inner, DomainIndex::new(2, 0, 0), 80)
        );
        let spin = Vector::new(0.25, -0.5, 0.75);
        let body = w.insert_body(
            satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1).angvel(spin),
        );
        w.assign_frame_local(body, inner, Position::new(12.0, 34.0, 56.0))
            .expect("assign body to nested domain");
        w.domain_register(outer).expect("register outer");
        w.domain_register(inner).expect("register inner");

        w.domain_unload(inner).expect("unload inner");
        assert!(
            w.frames_mut()
                .graph_mut()
                .set_archive_anchor(
                    inner,
                    mps_cosmos::storage::StoredCoord::Local([1.0, 2.0, 3.0]),
                )
                .is_err()
        );
        w.domain_unload(outer).expect("unload outer");
        assert_eq!(
            w.bodies().get(body).unwrap().body_type(),
            RigidBodyType::Fixed,
            "both caches are frozen"
        );

        let archive = w.build_domain_archive(outer).expect("archive outer");
        let archived = archive
            .bodies
            .iter()
            .find(|entry| entry.handle == body)
            .expect("nested body is included");
        assert_eq!(
            archived.body_type,
            RigidBodyType::Dynamic,
            "the nested cache holds the original type"
        );
        assert_eq!(archived.angular_velocity, spin);

        w.domain_load(outer).expect("load outer");
        assert_eq!(w.domain_is_loaded(inner), Some(false));
        assert!(!w.frames_mut().graph_mut().set_origin(inner, Offset::ZERO));
        assert_eq!(
            w.bodies().get(body).unwrap().body_type(),
            RigidBodyType::Fixed,
            "outer load must preserve the nested domain's frozen state"
        );
        w.domain_load(inner).expect("load inner");
        assert_eq!(
            w.bodies().get(body).unwrap().body_type(),
            RigidBodyType::Dynamic
        );
        assert_eq!(w.bodies().get(body).unwrap().angvel(), spin);
    }

    // ------------------------------------------------ 3. Reload restores

    /// After unload -> load, the in-frame coordinates and velocity, the frame state and the body type all return to their pre-unload values.
    #[test]
    fn load_restores_the_authoritative_state() {
        let (mut w, domain, h) = domain_world();
        assert_eq!(w.domain_register(domain), Ok(()));

        let body_frame = w.frames().state(h).expect("framed").frame();
        let body_position = Position::new(1.5e11 + 17.0, -23.0, 31.0);
        let body_velocity = Vector::new(12.5, -7.25, 3.125);
        let body_angular_velocity = Vector::new(-0.75, 1.25, 2.5);
        let domain_origin = Offset::new(4.0, -5.0, 6.0);
        let domain_rotation =
            Rotation::from_axis_angle(Vector::new(1.0, 2.0, -1.0).normalize(), 0.37);
        let domain_angular_velocity = Vector::new(0.125, -0.25, 0.5);
        {
            let frames = w.frames_mut();
            frames.set_local_position(h, body_position);
            frames.set_velocity(h, body_velocity);
            let graph = frames.graph_mut();
            assert!(graph.set_origin(domain, domain_origin));
            assert!(graph.set_rotation(domain, domain_rotation));
            assert!(graph.set_angular_velocity(domain, domain_angular_velocity));
        }
        let before_body_type = w.bodies().get(h).expect("body exists").body_type();

        assert_eq!(w.domain_unload(domain), Ok(()));
        assert_eq!(
            w.bodies().get(h).expect("body still exists").body_type(),
            RigidBodyType::Fixed
        );
        assert_eq!(
            w.bodies().get(h).expect("body still exists").linvel(),
            Vector::ZERO
        );
        assert_eq!(
            w.bodies().get(h).expect("body still exists").angvel(),
            Vector::ZERO
        );
        // Unloaded domains are immutable: attempts to diverge from the cache are
        // rejected, and cannot make a later load resurrect a stale graph/body.
        let frames = w.frames_mut();
        frames.set_local_position(h, Position::new(0.0, 0.0, 0.0));
        frames.set_velocity(h, Vector::ZERO);
        let graph = frames.graph_mut();
        assert!(!graph.set_origin(domain, Offset::new(0.0, 0.0, 0.0)));
        assert!(!graph.set_rotation(domain, Rotation::IDENTITY));
        assert!(!graph.set_angular_velocity(domain, Vector::ZERO));
        assert!(!graph.set_origin(body_frame, domain_origin));
        assert!(!graph.set_rotation(body_frame, domain_rotation));
        assert!(!graph.set_angular_velocity(body_frame, domain_angular_velocity));
        assert_eq!(w.domain_load(domain), Ok(()));
        assert_eq!(w.domain_is_loaded(domain), Some(true));

        let after_pos = w.frames().state(h).expect("framed").position();
        let after_vel = w.frames().state(h).expect("framed").velocity;
        let after_frame = w.frames().graph().frame(domain).unwrap();
        let after_body_frame = w.frames().graph().frame(body_frame).unwrap();
        let after_body = w.bodies().get(h).expect("body exists");
        assert_eq!(
            after_pos, body_position,
            "all in-frame position axes are restored"
        );
        assert_eq!(
            after_vel, body_velocity,
            "all in-frame velocity axes are restored"
        );
        assert_eq!(after_body.linvel(), body_velocity);
        assert_eq!(after_body.angvel(), body_angular_velocity);
        assert_eq!(
            after_body.body_type(),
            before_body_type,
            "body type is restored"
        );
        assert_eq!(after_frame.origin(), domain_origin);
        assert_eq!(after_frame.rotation(), domain_rotation);
        assert_eq!(after_frame.angular_velocity(), domain_angular_velocity);
        assert_eq!(after_body_frame.origin(), Offset::new(1.0e20, 0.0, 0.0));
        assert_eq!(after_body_frame.rotation(), Rotation::IDENTITY);
        assert_eq!(after_body_frame.angular_velocity(), Vector::ZERO);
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
