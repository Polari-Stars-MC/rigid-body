#[cfg(test)]
mod tests {
    use mps_core::rapier::forces::*;
    use rapier3d::prelude::{
        ColliderSet, NarrowPhase, RigidBodyBuilder, RigidBodyHandle, RigidBodySet, Vector,
    };
    use smallvec::SmallVec;

    /// A trivial test law that just records that it was called.
    struct TestLaw {
        enabled: bool,
        call_count: std::sync::atomic::AtomicU32,
    }

    impl TestLaw {
        fn new(enabled: bool) -> Self {
            Self {
                enabled,
                call_count: std::sync::atomic::AtomicU32::new(0),
            }
        }

        fn call_count(&self) -> u32 {
            self.call_count.load(std::sync::atomic::Ordering::Relaxed)
        }
    }

    impl ForceLaw for TestLaw {
        fn law_type(&self) -> ForceLawType {
            ForceLawType::Custom(999)
        }

        fn enabled(&self) -> bool {
            self.enabled
        }

        fn apply(&self, facade: &mut ForceFacade<'_>) {
            self.call_count
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            facade.max_reynolds = facade.max_reynolds.max(42.0);
        }

        fn clone_box(&self) -> Box<dyn ForceLaw> {
            Box::new(Self {
                enabled: self.enabled,
                call_count: std::sync::atomic::AtomicU32::new(self.call_count()),
            })
        }
    }

    fn make_facade<'a>(
        bodies: &'a mut RigidBodySet,
        colliders: &'a mut ColliderSet,
        narrow_phase: &'a NarrowPhase,
        log: &'a mut Vec<Option<BodyForceLog>>,
        pending: &'a mut SmallVec<[mps_core::rapier::events::PendingForce; 128]>,
        friction: &'a mut Vec<(RigidBodyHandle, RigidBodyHandle, Vector)>,
        scratch_force_pairs: &'a mut SmallVec<[(RigidBodyHandle, Vector); 64]>,
        scratch_force_pairs_alt: &'a mut SmallVec<[(RigidBodyHandle, Vector); 64]>,
        scratch_body_data: &'a mut SmallVec<[(RigidBodyHandle, f64, Vector); 64]>,
    ) -> ForceFacade<'a> {
        ForceFacade::new(
            bodies,
            colliders,
            narrow_phase,
            1.0 / 60.0,
            log,
            pending,
            friction,
            scratch_force_pairs,
            scratch_force_pairs_alt,
            scratch_body_data,
        )
    }

    #[test]
    fn registry_register_and_apply() {
        let mut reg = ForceRegistry::new();
        assert!(reg.is_empty());

        let law = TestLaw::new(true);
        let handle = reg.register(Box::new(law));
        assert_eq!(reg.len(), 1);
        assert!(!reg.is_empty());

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let mut log: Vec<Option<BodyForceLog>> = Vec::new();
        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );
        let report_before = facade.drain_report();
        assert_eq!(report_before.max_reynolds_number, 0.0);

        // Apply via registry → facade
        reg.apply_at(0, &mut facade);
        let report = facade.drain_report();
        assert_eq!(report.max_reynolds_number, 42.0);

        let law_ref = reg.get(handle).unwrap();
        assert_eq!(law_ref.law_type(), ForceLawType::Custom(999));
        assert!(law_ref.enabled());
    }

    #[test]
    fn registry_skips_disabled_laws() {
        let mut reg = ForceRegistry::new();
        reg.register(Box::new(TestLaw::new(false)));
        assert_eq!(reg.len(), 1);

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let mut log: Vec<Option<BodyForceLog>> = Vec::new();
        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );

        reg.apply_at(0, &mut facade);
        let report = facade.drain_report();
        assert_eq!(report.max_reynolds_number, 0.0);
    }

    #[test]
    fn registry_unregister() {
        let mut reg = ForceRegistry::new();
        let h1 = reg.register(Box::new(TestLaw::new(true)));
        let h2 = reg.register(Box::new(TestLaw::new(true)));
        assert_eq!(reg.len(), 2);

        assert!(reg.unregister(h1));
        assert_eq!(reg.len(), 1);
        assert!(!reg.unregister(h1));
        assert!(reg.get(h1).is_none());
        assert!(reg.get(h2).is_some());
    }

    #[test]
    fn registry_find_by_type() {
        let mut reg = ForceRegistry::new();
        let h1 = reg.register(Box::new(TestLaw::new(true)));
        let h2 = reg.register(Box::new(TestLaw::new(true)));
        let h3 = reg.register(Box::new(TestLaw::new(true)));

        let found = reg.find_by_type(ForceLawType::Custom(999));
        assert_eq!(found.len(), 3);
        assert!(found.contains(&h1));
        assert!(found.contains(&h2));
        assert!(found.contains(&h3));

        let not_found = reg.find_by_type(ForceLawType::AirDrag);
        assert!(not_found.is_empty());
    }

    #[test]
    fn registry_reuses_freed_slots() {
        let mut reg = ForceRegistry::new();
        let h1 = reg.register(Box::new(TestLaw::new(true)));
        let h2 = reg.register(Box::new(TestLaw::new(true)));
        assert!(reg.unregister(h1));
        assert!(reg.unregister(h2));
        assert!(reg.is_empty());

        let h3 = reg.register(Box::new(TestLaw::new(true)));
        assert_eq!(reg.len(), 1);
        assert!(reg.get(h3).is_some());
    }

    #[test]
    fn facade_add_force_and_report() {
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let mut log: Vec<Option<BodyForceLog>> = Vec::new();

        // Insert a dynamic body
        let builder = RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 0.0, 0.0));
        let handle = bodies.insert(builder.build());

        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );

        let force = Vector::new(10.0, 0.0, 0.0);
        assert!(facade.add_force(handle, force, ForceLawType::AirDrag));
        assert!(facade.add_force(
            handle,
            Vector::new(0.0, -50.0, 0.0),
            ForceLawType::PointGravity
        ));

        let report = facade.drain_report();
        let drag = report.contributions.get(ForceLawType::AirDrag).unwrap();
        assert_eq!(drag.body_count, 1);
        assert!((drag.total_force.x - 10.0).abs() < 1e-12);

        let grav = report
            .contributions
            .get(ForceLawType::PointGravity)
            .unwrap();
        assert_eq!(grav.body_count, 1);

        // The drain keeps the allocation and only empties the entries, so the log
        // is no longer literally empty but must hold no forces (see
        // `drain_report`).
        assert!(
            log.iter().all(|slot| slot
                .as_ref()
                .is_none_or(|entry| entry.forces.is_empty() && entry.torques.is_empty())),
            "the drained log must not keep this frame's forces"
        );
    }

    #[test]
    fn torque_is_not_reported_as_force() {
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let handle = bodies.insert(RigidBodyBuilder::dynamic().build());
        let mut log = Vec::new();
        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );

        assert!(facade.add_torque(handle, Vector::new(0.0, 0.0, 5.0), ForceLawType::ControlPID,));
        let report = facade.drain_report();
        assert!(report.contributions.is_empty());
        let legacy = report.to_legacy_report();
        assert_eq!(legacy.total_external_force.x, 0.0);
        assert_eq!(legacy.total_external_force.y, 0.0);
        assert_eq!(legacy.total_external_force.z, 0.0);
    }

    #[test]
    fn drain_report_reuses_the_body_log_allocation() {
        // `drain_report` used to `mem::take` the log and keep the empty `Vec`, so
        // every step reallocated one slot per body. The drained `Vec` must come
        // back with its elements emptied, so a second frame reuses the same
        // allocation.
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let handle = bodies.insert(RigidBodyBuilder::dynamic().build());
        let slots = handle.into_raw_parts().0 as usize + 1;

        let mut log: Vec<Option<BodyForceLog>> = Vec::with_capacity(64);
        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();

        {
            let mut facade = make_facade(
                &mut bodies,
                &mut colliders,
                &narrow_phase,
                &mut log,
                &mut pending,
                &mut friction,
                &mut scratch_force_pairs,
                &mut scratch_force_pairs_alt,
                &mut scratch_body_data,
            );
            assert!(facade.add_force(handle, Vector::new(1.0, 0.0, 0.0), ForceLawType::AirDrag));
            let report = facade.drain_report();
            assert_eq!(
                report
                    .contributions
                    .get(ForceLawType::AirDrag)
                    .unwrap()
                    .body_count,
                1
            );
        }

        assert_eq!(
            log.len(),
            slots,
            "one slot per touched body index survives the drain"
        );
        assert_eq!(
            log.capacity(),
            64,
            "the drain must hand the allocation back instead of replacing it"
        );
        assert!(
            log.iter().all(|slot| slot
                .as_ref()
                .is_none_or(|entry| entry.forces.is_empty() && entry.torques.is_empty())),
            "the drained entries must be empty for the next frame"
        );

        // Second frame: the same allocation is reused and the log fills again.
        {
            let mut facade = make_facade(
                &mut bodies,
                &mut colliders,
                &narrow_phase,
                &mut log,
                &mut pending,
                &mut friction,
                &mut scratch_force_pairs,
                &mut scratch_force_pairs_alt,
                &mut scratch_body_data,
            );
            assert!(facade.add_force(handle, Vector::new(2.0, 0.0, 0.0), ForceLawType::AirDrag));
            let report = facade.drain_report();
            assert_eq!(
                report
                    .contributions
                    .get(ForceLawType::AirDrag)
                    .unwrap()
                    .body_count,
                1
            );
        }
        assert_eq!(log.capacity(), 64, "the second frame must not reallocate");
        assert_eq!(log.len(), slots);
        assert!(
            log.iter().all(|slot| slot
                .as_ref()
                .is_none_or(|entry| entry.forces.is_empty() && entry.torques.is_empty())),
            "the second drain must empty the entries again"
        );
    }

    #[test]
    fn facade_skips_fixed_body() {
        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let mut log: Vec<Option<BodyForceLog>> = Vec::new();

        let builder = RigidBodyBuilder::fixed();
        let handle = bodies.insert(builder.build());

        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );
        assert!(facade.add_force(handle, Vector::new(10.0, 0.0, 0.0), ForceLawType::AirDrag));

        let report = facade.drain_report();
        assert!(report.contributions.is_empty());
    }

    #[test]
    fn force_report_to_legacy_conversion() {
        let mut report = ForceReport::default();
        report.add(
            ForceLawType::AirDrag,
            mps_core::rapier::ffi::vec3_to_rapier(mps_core::rapier::ffi::Vec3 {
                x: -10.0,
                y: 0.0,
                z: 0.0,
            }),
            3,
        );
        report.add(
            ForceLawType::PointGravity,
            mps_core::rapier::ffi::vec3_to_rapier(mps_core::rapier::ffi::Vec3 {
                x: 0.0,
                y: -50.0,
                z: 0.0,
            }),
            1,
        );

        let legacy = report.to_legacy_report();
        assert_eq!(legacy.drag_body_count, 3);
        assert_eq!(legacy.total_drag_force.x, -10.0);
        assert!(legacy.total_external_force.x == -10.0);
    }

    #[test]
    fn facade_persistent_and_event_forces_route_to_containers() {
        use rapier3d::dynamics::force_containers::{ForceContainer, ForceKind, Persistence};

        let mut bodies = RigidBodySet::new();
        let mut colliders = ColliderSet::new();
        let narrow_phase = NarrowPhase::new();
        let h = bodies.insert(RigidBodyBuilder::dynamic().build());

        let mut log: Vec<Option<BodyForceLog>> = Vec::new();
        let mut pending = SmallVec::new();
        let mut friction = Vec::new();
        let mut scratch_force_pairs = SmallVec::new();
        let mut scratch_force_pairs_alt = SmallVec::new();
        let mut scratch_body_data = SmallVec::new();
        let mut facade = make_facade(
            &mut bodies,
            &mut colliders,
            &narrow_phase,
            &mut log,
            &mut pending,
            &mut friction,
            &mut scratch_force_pairs,
            &mut scratch_force_pairs_alt,
            &mut scratch_body_data,
        );

        // Persistent thrust: set once via the kind-classified container model.
        let id = facade.add_persistent_force(
            h,
            Vector::new(0.0, 5.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            None,
            ForceKind::Thrust,
        );
        assert!(id != 0, "persistent force should be assigned an id");

        // Transient event force: current step only.
        let eid = facade.emit_event_force(
            h,
            Vector::new(1.0, 0.0, 0.0),
            Vector::new(0.0, 0.0, 0.0),
            None,
            ForceKind::Event,
        );
        assert!(eid != 0, "event force should be assigned an id");

        // Drain the report (records both forces); `facade`'s borrow of `bodies`
        // ends here (NLL), so we can inspect the live containers on the body below.
        let report = facade.drain_report();
        assert!(!report.contributions.is_empty());

        let c = bodies[h]
            .force_container(ForceKind::Thrust)
            .expect("thrust container created");
        assert_eq!(c.persistence(), Persistence::Persistent);
        assert_eq!(c.len(), 1);

        let ec = bodies[h]
            .force_container(ForceKind::Event)
            .expect("event container created");
        assert_eq!(ec.persistence(), Persistence::Transient);
        assert_eq!(ec.len(), 1);
    }

    // Moved here from the inline `mod tests` in mps-core/src/rapier/forces.rs.
    // The original test also asserted the intermediate state of `find_by_type`/`len`, which the tests above already cover;
    // only the genuinely unique one is kept here: batch unregister by type (`unregister_by_type`).
    #[test]
    fn unregister_by_type_removes_all_laws_of_that_type() {
        let mut reg = ForceRegistry::new();
        reg.register(Box::new(TestLaw::new(true)));
        reg.register(Box::new(TestLaw::new(true)));
        assert_eq!(reg.find_by_type(ForceLawType::Custom(999)).len(), 2);

        reg.unregister_by_type(ForceLawType::Custom(999));
        assert_eq!(reg.find_by_type(ForceLawType::Custom(999)).len(), 0);
        assert_eq!(reg.len(), 0);
    }
}
