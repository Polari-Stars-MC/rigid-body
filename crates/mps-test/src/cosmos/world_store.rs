//! `mps_cosmos::world_store` tests -- guarding world-level snapshots.
//!
//! Six assertion groups:
//!
//! 1. **Cold start**: save -> read back into a brand-new world -> keep stepping, bit-identical to "the original world running on";
//! 2. **Body definition complete**: mass / principal inertia / body type / damping / `gravity_scale` all come back (not just coordinates);
//! 3. **Gravity sources complete**: the irregular point masses and near-field parameters of an n-body source, and the J zonal coefficients of a celestial source, are not lost;
//! 4. **Configuration complete**: integrator / step size / softening / gravity anchor (a mistake here forks the world from the very first step);
//! 5. **Determinism**: writing the same state twice gives identical bytes;
//! 6. **Corruption detection**: magic/version/checksum/truncation/trailing bytes all error out.
//!
//! Groups 2 and 3 are the reason this module exists: `domain_store` stores only state, not definitions, so that archive
//! cannot be read back outside this process.

#![cfg(test)]

mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::body_role::BodyClass;
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::gravity::{CelestialSource, MassPoint};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
    use mps_cosmos::star_system::PlanetClass;
    use mps_cosmos::storage::{GalaxyDecimal, StoredCoord};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_cosmos::world_store::{
        WORLD_ARCHIVE_MAGIC, WORLD_ARCHIVE_MIN_VERSION, WORLD_ARCHIVE_VERSION, WorldStore,
        decode_world,
    };
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use rapier3d::prelude::{RigidBodyType, Vector};
    use std::path::PathBuf;

    fn temp_root(tag: &str) -> PathBuf {
        use std::sync::atomic::{AtomicU32, Ordering};
        static SEQ: AtomicU32 = AtomicU32::new(0);
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/world_store_tests")
            .join(format!("{}_{}_{}", std::process::id(), tag, n));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    fn config() -> CosmosWorldConfig {
        CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        }
    }

    /// A world with "a bit of everything": 4 frame levels + sector + universe domain + names + a framed body + an irregular n-body
    /// source + a celestial source.
    fn rich_world() -> CosmosWorld {
        let mut w = CosmosWorld::new(config());
        let universe = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(1, -2, 3),
            )
            .unwrap();
        w.frames_mut()
            .graph_mut()
            .set_name(domain, Some("Local Group"));
        let galaxy = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                domain,
                Offset::new(1.0e22, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Galaxy,
            )
            .unwrap();
        w.frames_mut()
            .graph_mut()
            .set_name(galaxy, Some("Milky Way"));
        let sector = w
            .frames_mut()
            .graph_mut()
            .add_sector(
                galaxy,
                SectorLattice::new(53).unwrap(),
                SectorIndex::new(-17, 42, -3),
            )
            .unwrap();
        w.frames_mut()
            .graph_mut()
            .set_name(sector, Some("Orion Arm Sector 0"));
        let star = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                sector,
                Offset::new(1.0e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        w.frames_mut().graph_mut().set_name(star, Some("Sun"));

        // One framed body.
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 2.5);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, star, Position::new(7.0e6, 1.0, -2.0))
            .expect("assign");

        // One irregular n-body source (with point masses + near-field parameters) -- storing only the mass would silently degrade it to a single point mass.
        let mut src = satellite_builder(5.0e24, Vector::ZERO, Vector::ZERO, 6.0e6);
        src = src.gravity_scale(0.0);
        let heavy = w.insert_body(src);
        w.add_n_body_irregular(
            heavy,
            5.0e24,
            vec![
                MassPoint {
                    local_offset: Vector::new(1.0e6, 0.0, 0.0),
                    gm: 1.0e14,
                },
                MassPoint {
                    local_offset: Vector::new(-1.0e6, 0.0, 0.0),
                    gm: 2.0e14,
                },
            ],
            2.0e6,
        );

        // One celestial source.
        let mut cel = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        cel.position = Vector::new(1.0e11, 0.0, 0.0);
        w.add_celestial(cel);

        w
    }

    /// **Cold start**: save -> read back into a brand-new world -> keep running, bit-identical to "the original world running on".
    ///
    /// This is why this module exists. The `domain_store` archive cannot do this step (it stores no body definitions).
    #[test]
    fn cold_start_matches_an_uninterrupted_world() {
        let root = temp_root("cold");
        let store = WorldStore::new(&root);

        // Original world: run 5 steps, save, run 5 more.
        let mut original = rich_world();
        for _ in 0..5 {
            original.step(1.0);
        }
        let archive = original.build_world_archive().expect("world archive");
        store.save("world", &archive).expect("save");
        for _ in 0..5 {
            original.step(1.0);
        }

        // Brand-new world: read the archive -> run 5 more steps.
        let loaded = store.load("world").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        for _ in 0..5 {
            restored.step(1.0);
        }

        assert_eq!(
            original.timestamp(),
            restored.timestamp(),
            "timestamps align"
        );
        assert_eq!(
            original.frames().graph().len(),
            restored.frames().graph().len(),
            "the frame counts agree"
        );

        // Compare body by body and bit by bit: position, velocity, mass properties.
        let mut compared = 0;
        for (h, a) in original.bodies().iter() {
            let Some(b) = restored.bodies().get(h) else {
                panic!("body {h:?} missing after cold start");
            };
            let sa = original
                .frames()
                .state(h)
                .map(|s| (s.position().to_vector(), s.velocity))
                .unwrap_or((a.translation(), a.linvel()));
            let sb = restored
                .frames()
                .state(h)
                .map(|s| (s.position().to_vector(), s.velocity))
                .unwrap_or((b.translation(), b.linvel()));
            assert_eq!(
                sa.0.x.to_bits(),
                sb.0.x.to_bits(),
                "cold start must reproduce x bit-for-bit for {h:?}"
            );
            assert_eq!(sa.0.y.to_bits(), sb.0.y.to_bits(), "y");
            assert_eq!(sa.0.z.to_bits(), sb.0.z.to_bits(), "z");
            assert_eq!(sa.1.x.to_bits(), sb.1.x.to_bits(), "vx");
            assert_eq!(sa.1.y.to_bits(), sb.1.y.to_bits(), "vy");
            assert_eq!(sa.1.z.to_bits(), sb.1.z.to_bits(), "vz");
            compared += 1;
        }
        assert_eq!(compared, 2, "both bodies must be compared");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The **body definition** must come back: mass, principal inertia, body type, damping, `gravity_scale`.
    ///
    /// Comparing only coordinates would miss these -- and they are the only basis for "is the body still the same weight".
    #[test]
    fn body_definitions_survive_the_roundtrip() {
        let root = temp_root("defs");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("w", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let loaded = store.load("w").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");

        for (h, a) in w.bodies().iter() {
            let b = restored.bodies().get(h).expect("body present");
            assert_eq!(a.mass().to_bits(), b.mass().to_bits(), "mass for {h:?}");
            assert_eq!(a.body_type(), b.body_type(), "body type for {h:?}");
            assert_eq!(
                a.gravity_scale().to_bits(),
                b.gravity_scale().to_bits(),
                "gravity_scale for {h:?}"
            );
            assert_eq!(a.linear_damping().to_bits(), b.linear_damping().to_bits());
            assert_eq!(a.angular_damping().to_bits(), b.angular_damping().to_bits());
            let ia = a.mass_properties().local_mprops.principal_inertia();
            let ib = b.mass_properties().local_mprops.principal_inertia();
            assert_eq!(ia.x.to_bits(), ib.x.to_bits(), "inertia x for {h:?}");
            assert_eq!(ia.y.to_bits(), ib.y.to_bits(), "inertia y for {h:?}");
            assert_eq!(ia.z.to_bits(), ib.z.to_bits(), "inertia z for {h:?}");
        }
        assert_eq!(restored.bodies().len(), w.bodies().len());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The **gravity source** must come back complete: the point masses and near-field parameters of an n-body source, and the J zonal coefficients of a celestial source.
    ///
    /// Storing only `gm` would degrade an irregular source to a single point mass -- the gravity changes and nothing reports an error. This guards that.
    #[test]
    fn gravity_sources_survive_the_roundtrip() {
        let root = temp_root("gravity");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("w", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let loaded = store.load("w").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");

        let a = w.n_body_sources();
        let b = restored.n_body_sources();
        assert_eq!(a.len(), b.len(), "n-body source count");
        for (x, y) in a.iter().zip(b.iter()) {
            assert_eq!(x.handle, y.handle);
            assert_eq!(x.gm.to_bits(), y.gm.to_bits(), "gm");
            assert_eq!(x.points.len(), y.points.len(), "point count");
            for (p, q) in x.points.iter().zip(y.points.iter()) {
                assert_eq!(p.gm.to_bits(), q.gm.to_bits(), "point gm");
                assert_eq!(p.local_offset.x.to_bits(), q.local_offset.x.to_bits());
            }
            assert_eq!(
                x.bounding_radius.to_bits(),
                y.bounding_radius.to_bits(),
                "bounding radius"
            );
            assert_eq!(
                x.near_field_factor.to_bits(),
                y.near_field_factor.to_bits(),
                "near field factor"
            );
        }

        let ca = w.celestials();
        let cb = restored.celestials();
        assert_eq!(ca.len(), cb.len(), "celestial count");
        for (x, y) in ca.iter().zip(cb.iter()) {
            assert_eq!(x.body.name, y.body.name, "celestial identity");
            assert_eq!(x.position.x.to_bits(), y.position.x.to_bits());
            assert_eq!(x.max_sh_degree, y.max_sh_degree, "sh degree");
            assert_eq!(x.enabled, y.enabled, "enabled");
            assert_eq!(x.j_zonal_n, y.j_zonal_n, "j_zonal length");
            assert_eq!(x.j_zonal_zonals, y.j_zonal_zonals, "j_zonal values");
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The **configuration** must come back: integrator / step size / softening.
    ///
    /// A wrong integrator advances at the wrong order -- every step is off, and no number reports an error.
    #[test]
    fn config_survives_the_roundtrip() {
        let root = temp_root("config");
        let store = WorldStore::new(&root);
        // The world must be **built with** these settings; otherwise the assertion checks "the value in a local variable", not the world's
        // real configuration (the first version of this test made exactly that mistake: asserting 1e12 while the world had 0).
        let mut cfg = config();
        cfg.orbit_integration = OrbitIntegration::Yoshida4;
        cfg.n_body_softening_sq = 1.0e12;
        cfg.verlet_substeps = 3;
        cfg.central_body = Some(mps_formula::celestial_data::get_celestial_body(
            CelestialBodyId::Sun,
        ));
        let mut w = CosmosWorld::new(cfg);
        // `sun_position` has no config entry point (it varies per scenario), so use the setter.
        w.set_sun_position(Vector::new(1.5e11, 0.0, 0.0));
        w.set_timestamp(1_234_567);
        let archive = w.build_world_archive().expect("world archive");
        store.save("w", &archive).expect("save");

        let loaded = store.load("w").expect("load");
        assert_eq!(loaded.dt, 1.0);
        assert_eq!(loaded.n_body_softening_sq, 1.0e12);
        assert_eq!(loaded.verlet_substeps, 3);
        assert_eq!(loaded.timestamp, 1_234_567, "timestamp is i64 micros");
        assert_eq!(
            loaded.integrator,
            mps_cosmos::world_store::integrator_code(OrbitIntegration::Yoshida4),
            "the archive must carry the world's integrator"
        );

        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        assert_eq!(restored.orbit_integration(), OrbitIntegration::Yoshida4);
        assert_eq!(restored.timestamp(), 1_234_567);
        assert_eq!(restored.n_body_softening_sq(), 1.0e12);
        // Physical environment (v4): every one of these changes the force laws, and missing one forks the world from the first step.
        assert_eq!(loaded.sun_position.x, 1.5e11, "sun position archived");
        assert_eq!(
            loaded.central_body,
            Some(mps_cosmos::world_store::CelestialIdentity::Solar(0)),
            "central body = Sun (Solar(0)); v6 stores a full identity, not a bare id"
        );
        assert_eq!(
            restored.sun_position().x,
            1.5e11,
            "sun position must be restored, not left at the old world's value"
        );
        assert_eq!(
            restored.central_body().map(|b| b.name),
            Some("Sun"),
            "central body must be restored (it drives atmospheric/solar perturbations)"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Writing the same state twice gives identical bytes.
    #[test]
    fn archive_is_deterministic() {
        let root = temp_root("determinism");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("a", &w.build_world_archive().expect("world archive"))
            .expect("save 1");
        let first = std::fs::read(root.join("a.mpsworld")).unwrap();
        store
            .save("a", &w.build_world_archive().expect("world archive"))
            .expect("save 2");
        let second = std::fs::read(root.join("a.mpsworld")).unwrap();
        assert_eq!(
            first, second,
            "two writes of the same state must be identical"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// A corrupted archive always errors out instead of returning half a world.
    #[test]
    fn corrupt_archives_are_rejected() {
        let root = temp_root("corrupt");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("a", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let good = std::fs::read(root.join("a.mpsworld")).unwrap();

        let mut bad = good.clone();
        bad[0] ^= 0xFF;
        assert!(decode_world(&bad).is_err(), "bad magic");

        let mut bad = good.clone();
        bad[4] = 0xFF;
        assert!(decode_world(&bad).is_err(), "bad version");

        let mut bad = good.clone();
        let last = bad.len() - 1;
        bad[last] ^= 0x01;
        assert!(decode_world(&bad).is_err(), "checksum catches a bit flip");

        assert!(decode_world(&good[..10]).is_err(), "truncated header");
        assert!(
            decode_world(&good[..good.len() - 1]).is_err(),
            "truncated body"
        );

        let mut extra = good.clone();
        extra.push(0);
        assert!(decode_world(&extra).is_err(), "trailing bytes");

        assert_eq!(WORLD_ARCHIVE_MAGIC, 0x5753_504D);
        assert_eq!(
            WORLD_ARCHIVE_VERSION, 7,
            "v2 arena, v3 orientation, v4 physics environment, v5 named non-solar \
             celestials, v6 central-body identity, v7 exact frame anchors + declared \
             body classes"
        );
        assert_eq!(
            WORLD_ARCHIVE_MIN_VERSION, 1,
            "v1 archives must stay readable"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **A v1 archive must still be readable** (forward compatibility: new fields may default).
    ///
    /// The migration strategy is "every new field defaults", so `decode_world` accepts
    /// `MIN_VERSION..=VERSION` rather than only the latest value. This test **trims the current archive back to v1, segment
    /// by segment** (dropping the arena segment and the physical-environment segment) and asserts that it decodes, that `arena == None`, and that the
    /// physical configuration all takes its default values.
    ///
    /// The reverse does not hold and should not: an old program must reject a new archive because the missing fields cannot be filled in.
    #[test]
    fn v1_archives_stay_readable() {
        let root = temp_root("v1");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let archive = w.build_world_archive().expect("world archive");
        store.save("w", &archive).expect("save");
        let current = std::fs::read(root.join("w.mpsworld")).unwrap();

        // Trim back to v1 segment by segment from the tail, in the reverse order of writing.
        // Layout: magic(4) version(2) reserved(1) checksum(8) body...
        let mut body = current[15..].to_vec();

        // 0) body-class section (v7): rich_world declares no classes, so the section is exactly
        //    flag(1 = present) + count(0) -> two bytes, and it is the last thing written.
        assert_eq!(
            &body[body.len() - 2..],
            &[1u8, 0u8],
            "an unclassified world still writes the empty v7 class section"
        );
        body.truncate(body.len() - 2);

        // 1) arena segment (v2): rich_world does not enable the arena -> zero bytes.
        assert_eq!(
            *body.last().unwrap(),
            0,
            "rich_world has no arena, so the trailing arena flag is a single 0"
        );
        body.pop();

        // 2) physical-environment segment (v4): 3x f64 sun position + varint central body + u8 adaptive flag
        //    + f64 tolerance + u8 relativity code.
        body.truncate(body.len() - (3 * 8 + 1 + 1 + 8 + 1));

        let mut v1 = Vec::with_capacity(body.len() + 15);
        v1.extend_from_slice(&current[0..4]); // magic
        v1.extend_from_slice(&1u16.to_le_bytes()); // version = 1
        v1.push(0); // reserved
        let mut sum = 0xcbf2_9ce4_8422_2325u64;
        for b in &body {
            sum ^= *b as u64;
            sum = sum.wrapping_mul(0x0000_0100_0000_01B3);
        }
        v1.extend_from_slice(&sum.to_le_bytes());
        v1.extend_from_slice(&body);

        let decoded = decode_world(&v1).expect("a v1 archive must still decode");
        assert_eq!(decoded.arena, None, "v1 has no arena section");
        assert_eq!(
            decoded.sun_position,
            Vector::ZERO,
            "v1 has no sun position → default"
        );
        assert_eq!(decoded.central_body, None, "v1 has no central body");
        assert!(!decoded.adaptive_substeps, "v1 defaults to fixed substeps");
        assert_eq!(decoded.relativistic_correction, 0, "v1 defaults to no PN");
        assert_eq!(decoded.frames.len(), archive.frames.len(), "frames survive");

        // The converse: an archive newer than the current version must be rejected (the missing fields cannot be filled in).
        let mut future = current.clone();
        future[4] = 0xFF;
        future[5] = 0x00;
        assert!(
            decode_world(&future).is_err(),
            "a future version must be rejected, not guessed"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The arena **capacity** round-trips with the snapshot; the contents are not stored (that is the host-mapped output channel).
    #[test]
    fn arena_capacity_survives_but_not_its_contents() {
        let root = temp_root("arena");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        assert!(w.create_shared_arena(128, 32), "create arena");
        let archive = w.build_world_archive().expect("world archive");
        assert_eq!(archive.arena, Some((128, 32)), "capacity is archived");

        store.save("w", &archive).expect("save");
        let mut restored = CosmosWorld::new(config());
        restored
            .restore_world(&store.load("w").expect("load"))
            .expect("restore");

        let again = restored.build_world_archive().expect("world archive");
        assert_eq!(
            again.arena,
            Some((128, 32)),
            "the rebuilt arena keeps the same capacity"
        );

        // A world with no arena: after a restore there should be no extra one out of nowhere.
        let plain = CosmosWorld::new(config());
        store
            .save(
                "plain",
                &plain.build_world_archive().expect("world archive"),
            )
            .expect("save");
        let mut norest = CosmosWorld::new(config());
        norest
            .restore_world(&store.load("plain").expect("load"))
            .expect("restore");
        assert_eq!(
            norest.build_world_archive().expect("world archive").arena,
            None,
            "no arena invented"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Path constraint: a name must not traverse directories, and a relative path is rejected.
    #[test]
    fn archive_paths_are_contained_and_absolute() {
        let root = temp_root("paths");
        let store = WorldStore::new(&root);
        for bad in ["../evil", "a/b", "..", "", "a\\b"] {
            assert!(
                store.archive_path(bad).is_err(),
                "{bad:?} must be rejected as a file stem"
            );
        }
        let ok = store.archive_path("save1").unwrap();
        assert!(ok.starts_with(&root));
        assert!(ok.to_string_lossy().ends_with(".mpsworld"));

        let w = rich_world();
        let archive = w.build_world_archive().expect("world archive");
        assert!(
            store
                .save_archive_to(std::path::Path::new("relative.mpsworld"), &archive)
                .is_err(),
            "relative paths must be rejected (they drift with the process CWD)"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The **identity** of a frame (name / level / sector / universe domain) must come back in the snapshot too.
    #[test]
    fn frame_identity_survives_the_roundtrip() {
        let root = temp_root("frames");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("w", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let loaded = store.load("w").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");

        let g = restored.frames().graph();
        let names: Vec<&str> = g.ids().filter_map(|id| g.frame(id)?.name()).collect();
        assert!(names.contains(&"Milky Way"), "galaxy name");
        assert!(names.contains(&"Orion Arm Sector 0"), "sector name");
        assert!(names.contains(&"Sun"), "star name");

        let domain = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.domain_entry()).is_some())
            .expect("domain frame");
        let entry = g.frame(domain).unwrap().domain_entry().unwrap();
        assert_eq!(entry.edge_exp(), 80, "domain edge exponent");
        assert_eq!(
            mps_cosmos::domain::DomainIndex::from_bytes(entry.encoded()),
            DomainIndex::new(1, -2, 3),
            "domain index survives"
        );

        let sector = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.sector()).is_some())
            .expect("sector frame");
        assert_eq!(
            g.frame(sector).unwrap().sector(),
            Some((SectorIndex::new(-17, 42, -3), 53))
        );
        assert_eq!(g.frame(sector).unwrap().level(), Some(FrameLevel::Sector));
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **Invalid metadata must fail the whole restore** rather than silently dropping identity.
    ///
    /// `set_sector` / `set_domain` reject values such as `edge_exp > 1023` and return `false`.
    /// The first version of `restore_world` discarded that return value: a snapshot tampered to `edge_exp = 5000` restored
    /// **successfully**, and only `Frame::sector()` quietly became `None`. The world looked fine and the dynamics
    /// were fine too, and only "load/unload by block" was broken -- no number reported an error. This guard pins it.
    #[test]
    fn invalid_frame_metadata_must_fail_the_restore() {
        use mps_cosmos::world_store::WorldStoreError;

        let mut w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");
        let sector_edge = archive
            .frames
            .iter_mut()
            .find_map(|f| f.sector.as_mut())
            .expect("rich_world has a sector frame");
        sector_edge.1 = 5000; // > 1023: set_sector will definitely reject it

        let mut fresh = CosmosWorld::new(config());
        let err = fresh
            .restore_world(&archive)
            .expect_err("an unrepresentable edge_exp must fail the restore, not be dropped");
        assert!(
            matches!(err, WorldStoreError::Frame(_)),
            "expected a frame error, got {err:?}"
        );
        let _ = &mut w;
    }

    /// An invalid `edge_exp` / an unrepresentable sector index is rejected **at decode time**.
    ///
    /// Division of labour with the previous case: that one pins "no silent loss at restore time", this one pins "a broken file can be
    /// localised to a segment". Both layers are needed -- a decode-time error says "which segment the file is broken in", a restore-time error says
    /// "the archive does not fit the world model", and the host reacts differently to those two (re-export vs upgrade the program).
    #[test]
    fn invalid_metadata_is_rejected_at_decode_time() {
        let root = temp_root("decode_bounds");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let archive = w.build_world_archive().expect("world archive");
        store.save("w", &archive).expect("save");
        let good = std::fs::read(root.join("w.mpsworld")).unwrap();
        assert!(
            decode_world(&good).is_ok(),
            "the untampered archive decodes"
        );

        // Editing bytes directly is fragile (the checksum must be recomputed); this uses the "change a field -> re-encode -> decode" route
        // so that the real encoder runs through the public save path.
        let mut bad_edge = archive.clone();
        for f in bad_edge.frames.iter_mut() {
            if let Some((_, e)) = &mut f.sector {
                *e = mps_cosmos::sector::MAX_EDGE_EXP + 1;
            }
        }
        assert!(
            store.save("bad", &bad_edge).is_ok(),
            "the writer does not police semantics (it is a faithful dump)"
        );
        let err = store
            .load("bad")
            .expect_err("an out-of-range edge_exp must be rejected while decoding");
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData, "got {err:?}");

        // A sector index outside the exact radius (`2^52`): rejected at decode time as well.
        let mut bad_index = archive.clone();
        for f in bad_index.frames.iter_mut() {
            if let Some((idx, _)) = &mut f.sector {
                *idx = SectorIndex::new(mps_cosmos::sector::MAX_SECTOR_INDEX + 1, 0, 0);
            }
        }
        store.save("bad2", &bad_index).expect("save");
        let err = store
            .load("bad2")
            .expect_err("an unrepresentable sector index must be rejected while decoding");
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData, "got {err:?}");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **An unloaded domain must be restored as it was**: registry state + body type + freezing.
    ///
    /// This is a mistake the first version of this module really made: `domain_unload` freezes the domain's dynamic bodies as `Fixed`,
    /// and the snapshot read the live body's `body_type` directly, so "frozen" was stored as the definition. After a cold start the
    /// registry is empty again and nobody unfreezes anything -- **those bodies stay still forever, with no error reported**.
    ///
    /// This pins three things at once:
    /// 1. the body type in the snapshot is the true value from **before** the unload (not `Fixed`);
    /// 2. after the restore the registry contains this domain, in the unloaded state;
    /// 3. after `domain_load` the body returns to its original dynamic type and can move again.
    #[test]
    fn unloaded_domains_survive_the_roundtrip() {
        use mps_cosmos::domain::{DomainIndex, DomainLattice};

        let root = temp_root("unloaded");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        let uni = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let dom = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                uni,
                DomainLattice::default_domain(),
                DomainIndex::new(1, 2, 3),
            )
            .unwrap();
        let h = w.insert_body(satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, 7000.0, 0.0),
            0.1,
        ));
        w.assign_frame_local(h, dom, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();
        w.domain_register(dom).unwrap();
        w.domain_unload(dom).unwrap();
        // Precondition: the live body really is frozen (otherwise this test would not exercise the real thing).
        assert_eq!(
            w.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Fixed,
            "precondition: unload freezes dynamic bodies"
        );

        let archive = w.build_world_archive().expect("world archive");
        assert_eq!(archive.domains.len(), 1, "registry entry archived");
        assert!(!archive.domains[0].loaded, "archived as unloaded");
        let archived_type = archive
            .bodies
            .iter()
            .find(|b| b.handle == h)
            .unwrap()
            .body_type;
        assert_ne!(
            archived_type,
            RigidBodyType::Fixed,
            "the archive must record the ORIGINAL type, not the freeze"
        );

        store.save("w", &archive).expect("save");
        let mut restored = CosmosWorld::new(config());
        restored
            .restore_world(&store.load("w").expect("load"))
            .expect("restore");

        assert_eq!(
            restored.domain_is_loaded(dom),
            Some(false),
            "the registry entry must come back as unloaded"
        );
        assert_eq!(restored.domain_unloaded_count(), 1);
        assert_eq!(
            restored.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Fixed,
            "an unloaded domain's bodies stay frozen after restore"
        );

        // After loading it must be able to move again -- that is the real evidence that "the definition was not lost".
        restored.domain_load(dom).expect("load");
        assert_eq!(
            restored.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Dynamic,
            "domain_load must restore the original dynamic type"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// A mismatched frame index / handle must be **rejected** rather than producing a chimera.
    #[test]
    fn mismatched_ids_are_rejected() {
        use mps_cosmos::world_store::{WorldArchive, WorldStoreError};

        let mut w = CosmosWorld::new(config());
        let mut archive = w.build_world_archive().expect("world archive");
        // Forge a mismatched body record: the rebuilt handle is bound to disagree.
        archive.bodies.push(mps_cosmos::world_store::ArchivedBody {
            handle: rapier3d::prelude::RigidBodyHandle::from_raw_parts(999, 0),
            body_type: RigidBodyType::Dynamic,
            mass: 1.0,
            principal_inertia: Vector::splat(1.0),
            gravity_scale: 1.0,
            linear_damping: 0.0,
            angular_damping: 0.0,
            local_com: Vector::ZERO,
            frame: None,
            position: Position::from_vector(Vector::ZERO),
            velocity: Vector::ZERO,
            angular_velocity: Vector::ZERO,
            rotation: rapier3d::prelude::Rotation::IDENTITY,
            class: None,
        });
        let err = w.restore_world(&archive).unwrap_err();
        assert!(
            matches!(err, WorldStoreError::HandleMismatch { .. }),
            "a forged handle must be rejected, got {err:?}"
        );

        // An unknown integrator code.
        let mut archive: WorldArchive = CosmosWorld::new(config())
            .build_world_archive()
            .expect("world archive");
        archive.integrator = 200;
        let err = w.restore_world(&archive).unwrap_err();
        assert!(matches!(err, WorldStoreError::UnknownIntegrator(200)));
        let _ = &mut w;
    }

    /// **The pose must round-trip bit for bit**, and it must be a **quaternion** pose rather than an axis-angle one.
    ///
    /// This guards two traps:
    /// 1. The first version of `ArchivedBody` had **no rotation field at all**, so every restored body came back upright.
    ///    Inertia is anisotropic, so J2 torques / solar-pressure area / pointing all start from the wrong pose and drift silently.
    /// 2. `RigidBodyBuilder::rotation()` takes an **axis-angle vector** (`AngVector`), not a quaternion. Feeding it a quaternion
    ///    **does not error**, it just gives a completely different orientation.
    ///    `pose(Pose::from_parts(_, quat))` must be used instead.
    ///
    /// The criterion uses a **scrambled quaternion** rather than a small angle: at small angles `rotation(q)` and `pose(q)`
    /// happen to be close, so the confusion would not show up.
    #[test]
    fn body_orientation_survives_and_is_not_axis_angle_confused() {
        use rapier3d::prelude::Rotation;

        let root = temp_root("rotation");
        let store = WorldStore::new(&root);

        // A pose that is "clearly neither identity nor a small axis-angle": 137 deg about an arbitrary axis.
        let axis = Vector::new(0.3, -0.5, 0.81).normalize();
        let q = Rotation::from_axis_angle(axis, 137.0_f64.to_radians());

        let mut w = CosmosWorld::new(config());
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 2.0);
        b = b.pose(rapier3d::prelude::Pose::from_parts(Vector::ZERO, q));
        let h = w.insert_body(b);

        let archive = w.build_world_archive().expect("world archive");
        let archived = archive.bodies.iter().find(|x| x.handle == h).unwrap();
        assert_eq!(
            archived.rotation.x.to_bits(),
            q.x.to_bits(),
            "x must be archived"
        );

        store.save("w", &archive).expect("save");
        let mut restored = CosmosWorld::new(config());
        restored
            .restore_world(&store.load("w").expect("load"))
            .expect("restore");

        let got = *restored.bodies().get(h).unwrap().rotation();
        for (name, a, e) in [
            ("x", got.x, q.x),
            ("y", got.y, q.y),
            ("z", got.z, q.z),
            ("w", got.w, q.w),
        ] {
            assert_eq!(
                a.to_bits(),
                e.to_bits(),
                "quaternion {name} must survive bit-for-bit \
                 (a mismatch here usually means the quaternion was fed to \
                  `builder.rotation()` which expects an axis-angle vector)"
            );
        }
        let _ = std::fs::remove_dir_all(&root);
    }
    /// **A NaN / Inf inside an archive must be rejected at decode time**.
    ///
    /// Early decoders just copied the bytes with `f64::from_le_bytes`. A NaN mass turns `MassProperties` into
    /// NaN and a NaN position walks straight into the physics. A NaN on a framed body is caught by `FrameScope`, but an **unframed**
    /// body goes through `set_translation` unhindered -- the world is all NaN from then on, with no error at all.
    #[test]
    fn non_finite_values_are_rejected_while_decoding() {
        let root = temp_root("nonfinite");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("w", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let good = std::fs::read(root.join("w.mpsworld")).unwrap();
        assert!(
            decode_world(&good).is_ok(),
            "the untampered archive decodes"
        );

        // Use the "change a field -> re-encode -> decode" route, running the real encoder instead of hand-editing bytes.
        for (name, mutate) in [("mass", 0usize), ("dt", 1), ("gravity", 2)] {
            let mut bad = w.build_world_archive().expect("world archive");
            match mutate {
                0 => bad.bodies[0].mass = f64::NAN,
                1 => bad.dt = f64::INFINITY,
                _ => bad.gravity = Vector::new(f64::NAN, 0.0, 0.0),
            }
            store
                .save("bad", &bad)
                .expect("the writer is a faithful dump");
            let err = match store.load("bad") {
                Ok(_) => panic!("{name}: NaN/Inf must be rejected while decoding"),
                Err(e) => e,
            };
            assert_eq!(
                err.kind(),
                std::io::ErrorKind::InvalidData,
                "{name}: expected InvalidData, got {err:?}"
            );
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **A world with star / exoplanet gravity sources must be storable and readable** (v5).
    ///
    /// This is the substantive acceptance of "archive the galaxy". Before the fix, `CelestialBodyId` had only the 10 solar-system
    /// bodies, so any other source was written into the archive as `CELESTIAL_ID_UNKNOWN(255)` and restoring it failed with
    /// `UnknownCelestial(255)` -- that is, **a world with stars simply could not be saved**.
    ///
    /// v5 writes "category + name" for non-solar-system bodies and looks the source back up by name on restore.
    #[test]
    fn stellar_and_exoplanet_sources_survive_a_round_trip() {
        use mps_cosmos::exoplanets::{build_exoplanet_systems, register_exoplanet_gravity};
        use mps_cosmos::galaxy::{build_nearby_stars, register_stellar_gravity};
        use mps_cosmos::world_store::CelestialBodyKind;

        let root = temp_root("named_celestials");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(CosmosWorldConfig::default());
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let n_stars = register_stellar_gravity(&mut w, &stars);
        assert_eq!(n_stars, 30, "the whole stellar catalogue is registered");
        let exo = build_exoplanet_systems(&mut w, &stars);
        let n_planets = register_exoplanet_gravity(&mut w, &exo);
        assert_eq!(n_planets, 11, "every exoplanet with a measured mass");
        assert_eq!(w.celestials().len(), n_stars + n_planets);

        let archive = w.build_world_archive().expect("world archive");
        // Identity is expressed correctly: all 30 stars + 11 planets carry a category and a name.
        let named = archive
            .celestials
            .iter()
            .filter(|c| c.body_kind.is_some() && c.body_name.is_some())
            .count();
        assert_eq!(
            named,
            n_stars + n_planets,
            "all non-solar sources are named"
        );
        let kinds: std::collections::BTreeSet<_> = archive
            .celestials
            .iter()
            .filter_map(|c| c.body_kind)
            .collect();
        assert!(kinds.contains(&CelestialBodyKind::Stellar));
        assert!(kinds.contains(&CelestialBodyKind::Exoplanet));

        store.save("galaxy", &archive).expect("save");
        let loaded = store.load("galaxy").expect("load");
        let mut w2 = CosmosWorld::new(CosmosWorldConfig::default());
        w2.restore_world(&loaded)
            .expect("a world with stellar + exoplanet sources must restore");

        // Every source came back and its GM and name match exactly.
        assert_eq!(w2.celestials().len(), n_stars + n_planets);
        for (a, b) in w.celestials().iter().zip(w2.celestials().iter()) {
            assert_eq!(
                a.body.name, b.body.name,
                "source order and identity preserved"
            );
            assert_eq!(
                a.body.gm.to_bits(),
                b.body.gm.to_bits(),
                "{}: GM must survive the round trip",
                a.body.name
            );
            assert_eq!(a.frame, b.frame, "{}: frame must survive", a.body.name);
            assert_eq!(a.position, b.position, "{}: position", a.body.name);
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// When the **name** in the archive is not in the current table, it must error rather than silently substituting another body.
    ///
    /// Silent substitution means "after an upgrade the same save file quietly simulates differently" -- much harder to diagnose than a failed load.
    #[test]
    fn unknown_stellar_name_is_rejected_not_silently_substituted() {
        use mps_cosmos::galaxy::{build_nearby_stars, register_stellar_gravity};
        use mps_cosmos::world_store::{CelestialBodyKind, WorldStoreError};

        let mut w = CosmosWorld::new(CosmosWorldConfig::default());
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let mut archive = w.build_world_archive().expect("world archive");

        // Rename the first star source to a non-existent body.
        let first = archive
            .celestials
            .iter_mut()
            .find(|c| c.body_kind == Some(CelestialBodyKind::Stellar))
            .expect("a stellar source");
        first.body_name = Some("Nibiru".to_owned());

        let mut w2 = CosmosWorld::new(CosmosWorldConfig::default());
        match w2.restore_world(&archive) {
            Err(WorldStoreError::UnknownCelestialName(name)) => {
                assert_eq!(name, "Nibiru", "the error must name the missing body");
            }
            other => panic!("expected UnknownCelestialName, got {other:?}"),
        }
    }

    /// **An unnamed celestial** (host-built, in neither static table) cannot be
    /// expressed by the archive format.
    ///
    /// It used to be written as an illegal kind byte `0xFF`, which the decoder
    /// then always rejected: the save reported success while the file was
    /// permanently unreadable. The encoder now refuses it, so the failure happens
    /// **before** anything reaches the disk, with a reason the caller can act on.
    #[test]
    fn unnamed_celestial_is_refused_at_encode_time() {
        use mps_cosmos::world_store::{ArchivedCelestial, CELESTIAL_ID_UNKNOWN, CelestialBodyKind};

        // Category encoding bounds: only 0 and 1 are legal.
        assert_eq!(
            CelestialBodyKind::from_code(0),
            Some(CelestialBodyKind::Stellar)
        );
        assert_eq!(
            CelestialBodyKind::from_code(1),
            Some(CelestialBodyKind::Exoplanet)
        );
        assert!(CelestialBodyKind::from_code(2).is_none());
        assert!(CelestialBodyKind::from_code(0xFE).is_none());
        assert!(CelestialBodyKind::from_code(0xFF).is_none());

        let root = temp_root("unnamed_celestial");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");
        // Manually inject a source that has the id sentinel but no name.
        archive.celestials.push(ArchivedCelestial {
            body_id: CELESTIAL_ID_UNKNOWN,
            body_kind: None,
            body_name: None,
            position: Vector::ZERO,
            frame: None,
            max_sh_degree: 0,
            enabled: true,
            j_zonal: [0.0; 5],
            j_zonal_n: 0,
        });
        // The encoder now **refuses** such a source instead of writing an illegal
        // kind byte `0xFF`. That old behaviour returned success from
        // `cosmos_world_save` and produced a file no decoder would ever accept —
        // the failure only surfaced on load, after the data it held was gone.
        let err = match store.save("unnamed", &archive) {
            Ok(_) => panic!("an unnamed non-solar celestial must refuse to encode"),
            Err(e) => e,
        };
        assert_eq!(
            err.kind(),
            std::io::ErrorKind::InvalidData,
            "expected InvalidData, got {err:?}"
        );
        assert!(
            !root.join("unnamed.mpsworld").is_file(),
            "a refused save must not leave an unreadable file behind"
        );
        // Decode still rejects the illegal kind byte if it ever reaches a file
        // (e.g. written by an older build), so a stray archive cannot be trusted
        // into a world either.
        assert!(CelestialBodyKind::from_code(0xFF).is_none());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **An exact anchor has to survive the archive byte for byte, even where f64 cannot hold it** (v7).
    #[test]
    fn frame_anchor_survives_the_roundtrip() {
        let root = temp_root("anchor");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");

        // 1e21 m is a galaxy-scale origin, where one f64 step is 131072 m: `origin` physically
        // cannot spell the trailing 123456.789 m, so only the exact anchor can carry it.
        let anchor = StoredCoord::Galaxy([
            GalaxyDecimal::parse_metres("1000000000000000123456.789").expect("galaxy coordinate"),
            GalaxyDecimal::from_micros(0),
            GalaxyDecimal::from_micros(0),
        ]);
        let target = archive
            .frames
            .iter()
            .position(|f| f.parent.is_none())
            .expect("a root frame");
        archive.frames[target].anchor = Some(anchor.clone());

        store.save("anchor", &archive).expect("save");
        let first = std::fs::read(root.join("anchor.mpsworld")).unwrap();
        let loaded = store.load("anchor").expect("load");

        assert_eq!(
            loaded.frames[target].anchor.as_ref(),
            Some(&anchor),
            "the anchor has to come back exactly, not as its nearest f64"
        );
        assert!(
            loaded.anchor_rounding_m >= 1.0e4,
            "1e21 m cannot hold 123456.789 m in f64, so the loss has to be visible: {}",
            loaded.anchor_rounding_m
        );
        assert!(
            !loaded.body_class_lost,
            "a v7 archive always carries the class section"
        );

        // The new section must not depend on handle iteration order, so repeated saves are byte-equal.
        store.save("anchor-again", &archive).expect("save again");
        let second = std::fs::read(root.join("anchor-again.mpsworld")).unwrap();
        assert_eq!(first, second, "saving twice must produce identical bytes");

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **A declared body class has to survive the round trip, star index included** (v7).
    #[test]
    fn declared_body_classes_survive_the_roundtrip() {
        let root = temp_root("classes");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");
        assert!(archive.bodies.len() >= 2, "rich_world needs a few bodies");

        let system = archive.frames[0].id;
        let primary = archive.frames[1].id;
        // `star: 1` rather than 0, so a decoder that drops the star index cannot pass by accident.
        archive.bodies[0].class = Some(BodyClass::Planet {
            system,
            class: PlanetClass::SingleStar { star: 1 },
        });
        archive.bodies[1].class = Some(BodyClass::Satellite { primary });
        let expected: Vec<Option<BodyClass>> = archive.bodies.iter().map(|b| b.class).collect();

        store.save("classes", &archive).expect("save");
        let loaded = store.load("classes").expect("load");

        let seen: Vec<Option<BodyClass>> = loaded.bodies.iter().map(|b| b.class).collect();
        assert_eq!(seen, expected, "every declared class has to come back");
        assert_eq!(
            loaded.bodies[0].class,
            Some(BodyClass::Planet {
                system,
                class: PlanetClass::SingleStar { star: 1 },
            }),
            "the S-type star index is part of the record, not just the tag"
        );
        assert!(
            !loaded.body_class_lost,
            "a v7 archive can say what its bodies are"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **A v6 file cannot carry classes**, and the decode has to say so instead of guessing.
    #[test]
    fn v6_archives_report_lost_body_classes() {
        let root = temp_root("v6classes");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");

        // No anchors on purpose: the anchor bit lives inside a frame record and only exists from
        // v7, so a "v6" file that carried one would be lying about its own version.
        let system = archive.frames[0].id;
        archive.bodies[0].class = Some(BodyClass::Planet {
            system,
            class: PlanetClass::SingleStar { star: 0 },
        });
        store.save("v7", &archive).expect("save");
        let v7 = std::fs::read(root.join("v7.mpsworld")).unwrap();

        // The class section is the tail, so encoding the same archive with the classes cleared
        // yields exactly the prefix to keep - no hand-counted byte arithmetic to get wrong.
        let mut bare = archive.clone();
        for b in &mut bare.bodies {
            b.class = None;
        }
        store.save("bare", &bare).expect("save");
        let bare_bytes = std::fs::read(root.join("bare.mpsworld")).unwrap();
        assert!(
            v7.len() > bare_bytes.len(),
            "the class section has to cost bytes"
        );

        // The v6 file is the v7 file with the *whole* class section dropped. Encoding the same
        // archive with no classes makes that section exactly two bytes (present flag + zero
        // count), so the shared prefix is `bare` minus those two bytes.
        let cut = bare_bytes
            .len()
            .checked_sub(2)
            .expect("the empty class section is flag + count");
        assert_eq!(
            &v7[15..cut],
            &bare_bytes[15..cut],
            "the class section has to be the only difference between the two files"
        );
        let mut v6 = v7[..cut].to_vec();
        v6[4..6].copy_from_slice(&6u16.to_le_bytes());
        let mut sum = 0xcbf2_9ce4_8422_2325u64;
        for b in &v6[15..] {
            sum ^= *b as u64;
            sum = sum.wrapping_mul(0x0000_0100_0000_01B3);
        }
        // magic(4) version(2) reserved(1) checksum(8) -> the checksum lives at 7..15.
        v6[7..15].copy_from_slice(&sum.to_le_bytes());

        let old = decode_world(&v6).expect("a v6 archive must stay readable");
        assert!(old.body_class_lost, "v6 predates the class section");
        assert!(
            old.bodies.iter().all(|b| b.class.is_none()),
            "a v6 archive cannot say what a body is"
        );
        assert!(
            old.frames.iter().all(|f| f.anchor.is_none()),
            "a v6 archive carries no anchors"
        );
        assert_eq!(old.anchor_rounding_m, 0.0, "no anchor means no rounding");

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **"Never classified" is not "could not say"**: a current archive must not raise the lost flag.
    #[test]
    fn unclassified_worlds_do_not_report_lost_classes() {
        let root = temp_root("unclassified");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let archive = w.build_world_archive().expect("world archive");
        store.save("plain", &archive).expect("save");
        let loaded = store.load("plain").expect("load");

        assert!(
            !loaded.body_class_lost,
            "a v7 archive always has the class section, even when it is empty"
        );
        assert!(loaded.bodies.iter().all(|b| b.class.is_none()));
        assert!(loaded.frames.iter().all(|f| f.anchor.is_none()));
        assert_eq!(loaded.anchor_rounding_m, 0.0);

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **A reused world slot must not inherit the previous world's radio sub-world.**
    ///
    /// `restore_world_in_place` cleared frames / bodies / sources / domains / perturbations but not
    /// `radio`, so after "become that other world" the node table, the active signals and the
    /// **reflector handles** of the world that was just replaced were still there. Those handles
    /// point at rigid bodies that no longer exist, which is why `radio_step` silently dropped them
    /// on the next step instead of reporting anything.
    ///
    /// The Kahan accumulators are reset in the same place for the same reason; they cannot be
    /// observed from here (`kahan_state_debug` reports the default zero state for an empty slot),
    /// so this test pins the radio half, which is the one with an observable handle: the node and
    /// reflector counts.
    ///
    /// **Space weather is cleared there too**, for exactly the same reason: it is the previous
    /// world's Sun, not part of the archive, and a reused slot that kept it would fly the new
    /// scene's drag through the old scene's F10.7 - a silently wrong density and decay rate (the
    /// 2026-12-07 radio bug's class). Unlike the kahan half it *is* observable from here, through
    /// the world's own report accessor.
    #[test]
    fn restore_world_drops_the_previous_worlds_radio_state() {
        let mut world = CosmosWorld::new(config());
        let body = world.insert_body(satellite_builder(
            1.0,
            Vector::new(1.0e6, 0.0, 0.0),
            Vector::ZERO,
            0.1,
        ));
        world.enable_radio();
        world.radio_register_node(mps_cosmos::radio::RadioNode {
            id: 0x0123_4567_89AB_CDEF,
            pos: Vector::new(1.0e6, 0.0, 0.0),
            vel: Vector::ZERO,
            dir: Vector::Z,
            frequency: 1.0e9,
            power: 100.0,
            sensitivity: 1.0e-12,
            rx_gain: 1.0,
            tx_gain: 1.0,
            beam_angle: std::f64::consts::PI,
            rx_beam_angle: std::f64::consts::PI,
            owner_body: None,
        });
        assert!(
            world.radio_add_reflector(body, 1.0e5),
            "a live body can reflect"
        );
        assert_eq!(world.radio_node_count(), 1);
        assert_eq!(world.radio_reflector_count(), 1);
        // A solar-activity setting belongs to the world that configured it.
        assert!(
            world.set_space_weather(
                200.0,
                mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_QUIET_F107,
                mps_formula::spaceflight::perturbation::SOLAR_ACTIVITY_ALPHA_PER_SFU,
            ),
            "a finite space-weather setting must be accepted"
        );
        assert!(
            world.space_weather().is_some(),
            "the setting must be reported back before the restore"
        );

        // Restore a *different* world (an empty one) into this same handle.
        let archive = CosmosWorld::new(config())
            .build_world_archive()
            .expect("world archive");
        world.restore_world(&archive).expect("restore");

        assert_eq!(
            world.radio_node_count(),
            0,
            "the previous world's transceiver table must not survive the restore"
        );
        assert_eq!(
            world.radio_reflector_count(),
            0,
            "the previous world's reflector handles point at bodies that no longer exist"
        );
        assert!(
            !world.radio_enabled(),
            "the radio sub-world is reset to the state a freshly created world has"
        );
        assert!(
            world.space_weather().is_none(),
            "the previous world's solar activity must not survive the restore: a reused slot \
             would fly this scene's drag through the old scene's F10.7"
        );
    }
}
