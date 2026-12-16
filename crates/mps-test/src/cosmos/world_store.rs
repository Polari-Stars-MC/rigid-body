//! `mps_cosmos::world_store` tests -- guarding world-level snapshots.
//!
//! Seven assertion groups:
//!
//! 1. **Cold start**: save -> read back into a brand-new world -> keep stepping, bit-identical to "the original world running on";
//! 2. **Body definition complete**: mass / principal inertia / body type / damping / `gravity_scale` all come back (not just coordinates);
//! 3. **Gravity sources complete**: the irregular point masses and near-field parameters of an n-body source, and the J zonal coefficients of a celestial source, are not lost;
//! 4. **Configuration complete**: integrator / step size / softening / gravity anchor (a mistake here forks the world from the very first step), plus - since v8 - the per-body perturbation configuration, the space weather and the atmosphere model;
//! 5. **Determinism**: writing the same state twice gives identical bytes;
//! 6. **Corruption detection**: magic/version/checksum/truncation/trailing bytes all error out.
//!
//! Group 7 is the version contract that keeps all of the above readable across releases: a
//! v1..v8 archive must decode with the fields it could not carry set to their default, and must say
//! so instead of pretending the world never configured anything.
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

    /// Recompute the header checksum after a test rewrote the version / cut the file back to an
    /// older version.
    ///
    /// `decode_world` verifies the checksum over everything after the 15-byte header, so a
    /// hand-edited version byte has to be resealed or the test would only prove "a bad checksum is
    /// rejected". `magic(4) version(2) reserved(1) checksum(8)` -> the checksum lives at `7..15`.
    fn reseal(mut bytes: Vec<u8>) -> Vec<u8> {
        let mut sum = 0xcbf2_9ce4_8422_2325u64;
        for b in &bytes[15..] {
            sum ^= u64::from(*b);
            sum = sum.wrapping_mul(0x0000_0100_0000_01B3);
        }
        bytes[7..15].copy_from_slice(&sum.to_le_bytes());
        bytes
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
            WORLD_ARCHIVE_VERSION, 9,
            "v2 arena, v3 orientation, v4 physics environment, v5 named non-solar \
             celestials, v6 central-body identity, v7 exact frame anchors + declared \
             body classes, v8 environment configuration (perturbation / space weather / \
             atmosphere model), v9 flight-controller configuration + radio sub-world"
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

        // 0) flight + radio sections (v9): rich_world has no controller and radio is disabled, so
        //    the tail is `flight_section(1) | count(0) | radio_section(1) | enabled(0)` -> four
        //    bytes, and it is the last thing written.
        assert_eq!(
            &body[body.len() - 4..],
            &[1u8, 0u8, 1u8, 0u8],
            "a world with no controller / disabled radio still writes both empty v9 sections"
        );
        body.truncate(body.len() - 4);

        // 1) environment section (v8): rich_world configures nothing, so the section is exactly
        //    present flag(1) + zero perturbation count(0) + weather absent(0) + atmosphere absent(0)
        //    -> four bytes, and it is the last thing written before the v9 tail.
        assert_eq!(
            &body[body.len() - 4..],
            &[1u8, 0u8, 0u8, 0u8],
            "an unconfigured world still writes the empty v8 environment section"
        );
        body.truncate(body.len() - 4);

        // 2) body-class section (v7): rich_world declares no classes, so the section is exactly
        //    flag(1 = present) + count(0) -> two bytes.
        assert_eq!(
            &body[body.len() - 2..],
            &[1u8, 0u8],
            "an unclassified world still writes the empty v7 class section"
        );
        body.truncate(body.len() - 2);

        // 3) arena segment (v2): rich_world does not enable the arena -> zero bytes.
        assert_eq!(
            *body.last().unwrap(),
            0,
            "rich_world has no arena, so the trailing arena flag is a single 0"
        );
        body.pop();

        // 4) physical-environment segment (v4): 3x f64 sun position + varint central body + u8 adaptive flag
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

    /// The **finest level** (`Satellite`) survives the archive: level, name, parent and origin.
    ///
    /// The archive stores a level as its ordinal, so this pins the last row of that mapping (7)
    /// and the fact that a satellite frame built by `add_satellite` is restored as a satellite
    /// (restoration goes through the generic level path, which only checks the ordering).
    #[test]
    fn satellite_frame_survives_the_roundtrip() {
        let root = temp_root("satellite");
        let store = WorldStore::new(&root);
        let mut w = CosmosWorld::new(config());
        let planet = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Planet);
        let moon = w
            .frames_mut()
            .graph_mut()
            .add_satellite(planet, "Moon", Offset::new(3.844e8, 0.0, 0.0))
            .expect("a planet is the documented parent of a satellite");
        assert!(
            w.frames().graph().validate_structure().is_empty(),
            "the graph being archived must be structurally clean"
        );

        store
            .save("sat", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let loaded = store.load("sat").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");

        let g = restored.frames().graph();
        let sat = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.level()) == Some(FrameLevel::Satellite))
            .expect("the satellite frame must come back");
        assert_eq!(sat, moon, "frame ids are stable across the round trip");
        let f = g.frame(sat).unwrap();
        assert_eq!(f.name(), Some("Moon"));
        assert_eq!(f.parent().map(|p| p.index()), Some(planet.index()));
        assert_eq!(f.origin().xyz().0.to_bits(), 3.844e8f64.to_bits());
        assert!(
            g.validate_structure().is_empty(),
            "the restored graph must not be reported as a stray satellite"
        );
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

    /// A known integrator is not necessarily compatible with a framed body.
    /// Restore must apply the same mode gate as replay and reject the whole
    /// archive without changing the destination world.
    #[test]
    fn framed_archive_integrator_compatibility_is_transactional() {
        use mps_cosmos::frames::FrameError;
        use mps_cosmos::world_store::{WorldStoreError, integrator_code};

        let source = rich_world();
        let original = source.build_world_archive().expect("world archive");
        let framed = original
            .bodies
            .iter()
            .find(|body| body.frame.is_some())
            .expect("rich_world has a framed body");
        let (handle, frame, position, velocity) = (
            framed.handle,
            framed.frame.expect("framed"),
            framed.position,
            framed.velocity,
        );

        for mode in [
            OrbitIntegration::RapierForce,
            OrbitIntegration::Yoshida4Kahan,
            OrbitIntegration::ForestRuth8Kahan,
        ] {
            let mut target = rich_world();
            let before = target.build_world_archive().expect("before archive");
            let mut rejected = original.clone();
            rejected.integrator = integrator_code(mode);
            let err = target
                .restore_world(&rejected)
                .expect_err("an incompatible framed archive must be rejected");
            assert_eq!(
                err,
                WorldStoreError::Frame(FrameError::UnsupportedIntegrationMode),
                "mode {mode:?}"
            );
            assert_eq!(target.orbit_integration(), OrbitIntegration::Verlet);
            assert_eq!(
                target.build_world_archive().expect("after archive"),
                before,
                "a rejected restore must leave every archived world field unchanged for {mode:?}"
            );
        }

        for mode in [
            OrbitIntegration::Verlet,
            OrbitIntegration::Yoshida4,
            OrbitIntegration::ForestRuth8,
        ] {
            let mut supported = original.clone();
            supported.integrator = integrator_code(mode);
            let mut restored = CosmosWorld::new(config());
            restored
                .restore_world(&supported)
                .expect("supported framed modes must restore");
            assert_eq!(restored.orbit_integration(), mode);
            let state = restored.frames().state(handle).expect("framed state");
            assert_eq!(state.frame(), frame);
            assert_eq!(state.position(), position);
            assert_eq!(state.velocity, velocity);
        }

        // The compatibility gate applies to framed records, not to an ordinary
        // RapierForce world whose bodies all use host root/world coordinates.
        let mut flat = CosmosWorld::new(config());
        flat.insert_body(satellite_builder(1.0, Vector::ZERO, Vector::ZERO, 0.1));
        let mut flat_archive = flat.build_world_archive().expect("flat archive");
        flat_archive.integrator = integrator_code(OrbitIntegration::RapierForce);
        CosmosWorld::new(config())
            .restore_world(&flat_archive)
            .expect("an unframed RapierForce archive remains supported");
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

        // Encoding the same archive with the classes cleared yields exactly the prefix to keep, so
        // the byte arithmetic below only has to count the two fixed-width empty sections - no
        // hand-counted offset into the body records.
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

        // The v6 file is the v7 file with the *whole* class section, the v8 environment section and
        // both v9 sections dropped. Encoding the same archive with no classes makes the class
        // section exactly two bytes (present flag + zero count), the v8 section exactly four
        // (present flag + zero perturbation count + absent weather + absent atmosphere) and the two
        // v9 sections four (flight present + zero count, radio present + disabled), so the shared
        // prefix is `bare` minus those ten bytes.
        let cut = bare_bytes
            .len()
            .checked_sub(2 + 4 + 4)
            .expect("the empty class section is two bytes, the empty v8 and v9 sections four each");
        assert_eq!(
            &v7[15..cut],
            &bare_bytes[15..cut],
            "the class section has to be the only difference between the two files"
        );
        let mut v6 = v7[..cut].to_vec();
        v6[4..6].copy_from_slice(&6u16.to_le_bytes());
        let v6 = reseal(v6);

        let old = decode_world(&v6).expect("a v6 archive must stay readable");
        assert!(old.body_class_lost, "v6 predates the class section");
        assert!(
            old.environment_config_lost,
            "v6 predates the environment section too"
        );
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

    /// **The environment configuration has to come back, field for field** (v8).
    ///
    /// The per-body `PerturbationConfig` (drag, radiation pressure, solar wind, dynamical friction,
    /// eclipse shading, tides), the solar-activity setting and the forced planet are all
    /// **acceleration inputs**, not decoration: before v8 a save dropped them, so a cold start flew
    /// a world without any of it - the trajectory diverged from the first step and not one number
    /// reported an error.
    ///
    /// Every field is set to a value that differs from `PerturbationConfig::default()`, so a record
    /// that accidentally wrote the defaults cannot pass. The test also pins the archive's model
    /// code table to the C `COSMOS_ATMOSPHERE_*` codes and proves that the world really holds the
    /// decoded configuration by re-saving it (`save -> load -> restore -> save` is byte-identical).
    #[test]
    fn environment_config_survives_the_roundtrip() {
        use mps_cosmos::world::PerturbationConfig;
        use mps_cosmos::world_store::{atmosphere_code, atmosphere_from_code};
        use mps_formula::spaceflight::AtmosphereModel;

        let root = temp_root("environment");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        let configured = w.insert_body(satellite_builder(
            1200.0,
            Vector::ZERO,
            Vector::new(0.0, 7100.0, 0.0),
            1.5,
        ));
        let bare = w.insert_body(satellite_builder(
            900.0,
            Vector::ZERO,
            Vector::new(0.0, 7200.0, 0.0),
            1.5,
        ));
        let flown = PerturbationConfig {
            drag_coefficient: 2.05,
            area: 12.5,
            enable_drag: true,
            reflectivity: 1.45,
            optical_area: 3.75,
            enable_solar: true,
            solar_wind_proton_density: 5.0e6,
            solar_wind_speed: 425.0,
            solar_wind_area: 4.5,
            enable_solar_wind: true,
            friction_background_density: 1.0e-20,
            friction_coulomb_log: 6.5,
            enable_dynamical_friction: true,
            enable_eclipse: true,
            enable_tidal: true,
            love_number_k2: 0.41,
            tidal_q: 37.0,
            tidal_radius: 6.371e6,
        };
        w.set_perturbation(configured, flown);
        assert!(
            w.set_space_weather(182.0, 70.0, 0.018),
            "a finite solar-activity setting must be accepted"
        );
        w.set_atmosphere_model(Some(AtmosphereModel::Titan));

        let archive = w.build_world_archive().expect("world archive");
        store.save("env", &archive).expect("save");
        let saved = std::fs::read(root.join("env.mpsworld")).unwrap();
        assert_eq!(
            u16::from_le_bytes([saved[4], saved[5]]),
            9,
            "the written version number has to be 9"
        );

        let loaded = store.load("env").expect("load");
        assert!(
            !loaded.environment_config_lost,
            "a v8 archive always has the environment section, even when it is empty"
        );

        // Only the body that actually carries a configuration gets a record: "no configuration" is
        // not materialised as "the default configuration".
        assert_eq!(
            loaded.perturbations.len(),
            1,
            "an unconfigured body must not cost a record"
        );
        assert_eq!(
            loaded.perturbations[0].handle, configured,
            "the record belongs to the body the host configured"
        );
        assert_ne!(
            loaded.perturbations[0].handle, bare,
            "the unconfigured body must not inherit a record"
        );

        let got = loaded.perturbations[0].config;
        let floats: [(&str, f64, f64); 12] = [
            (
                "drag coefficient",
                got.drag_coefficient,
                flown.drag_coefficient,
            ),
            ("area", got.area, flown.area),
            ("reflectivity", got.reflectivity, flown.reflectivity),
            ("optical area", got.optical_area, flown.optical_area),
            (
                "solar-wind proton density",
                got.solar_wind_proton_density,
                flown.solar_wind_proton_density,
            ),
            (
                "solar-wind speed",
                got.solar_wind_speed,
                flown.solar_wind_speed,
            ),
            (
                "solar-wind area",
                got.solar_wind_area,
                flown.solar_wind_area,
            ),
            (
                "friction background density",
                got.friction_background_density,
                flown.friction_background_density,
            ),
            (
                "friction Coulomb log",
                got.friction_coulomb_log,
                flown.friction_coulomb_log,
            ),
            ("tidal k2", got.love_number_k2, flown.love_number_k2),
            ("tidal Q", got.tidal_q, flown.tidal_q),
            ("tidal radius", got.tidal_radius, flown.tidal_radius),
        ];
        for (name, a, b) in floats {
            assert_eq!(a.to_bits(), b.to_bits(), "{name} must survive bit for bit");
        }
        let switches: [(&str, bool, bool); 6] = [
            ("drag", got.enable_drag, flown.enable_drag),
            ("solar pressure", got.enable_solar, flown.enable_solar),
            ("solar wind", got.enable_solar_wind, flown.enable_solar_wind),
            (
                "dynamical friction",
                got.enable_dynamical_friction,
                flown.enable_dynamical_friction,
            ),
            ("eclipse", got.enable_eclipse, flown.enable_eclipse),
            ("tide", got.enable_tidal, flown.enable_tidal),
        ];
        for (name, a, b) in switches {
            assert_eq!(a, b, "the {name} switch must survive");
        }
        assert_eq!(
            got, flown,
            "every field of the configuration has to come back"
        );

        let weather = loaded.space_weather.expect("space weather archived");
        assert_eq!(weather.f107.to_bits(), 182.0f64.to_bits(), "F10.7");
        assert_eq!(
            weather.f107_ref.to_bits(),
            70.0f64.to_bits(),
            "F10.7 reference"
        );
        assert_eq!(weather.alpha.to_bits(), 0.018f64.to_bits(), "alpha");
        assert_eq!(
            loaded.atmosphere_model,
            Some(AtmosphereModel::Titan),
            "the forced planet has to be archived"
        );

        // The archive's model code table is the C `COSMOS_ATMOSPHERE_*` table, not a second
        // numbering: a host that selected the profile through the C API reads back what it set.
        for model in AtmosphereModel::ALL {
            assert_eq!(
                atmosphere_from_code(atmosphere_code(model)),
                Some(model),
                "the code round trips for {model:?}"
            );
        }
        assert_eq!(
            atmosphere_code(AtmosphereModel::Earth),
            mps_cosmos::ffi::COSMOS_ATMOSPHERE_EARTH as u8
        );
        assert_eq!(
            atmosphere_code(AtmosphereModel::Mars),
            mps_cosmos::ffi::COSMOS_ATMOSPHERE_MARS as u8
        );
        assert_eq!(
            atmosphere_code(AtmosphereModel::Titan),
            mps_cosmos::ffi::COSMOS_ATMOSPHERE_TITAN as u8
        );
        assert_eq!(
            atmosphere_code(AtmosphereModel::Jupiter),
            mps_cosmos::ffi::COSMOS_ATMOSPHERE_JUPITER as u8
        );
        assert!(
            atmosphere_from_code(4).is_none(),
            "an unknown profile code must not be guessed"
        );

        // The world has to **hold** what was decoded, not merely carry it in the archive: restore,
        // then re-save. A restore that silently dropped the table would produce a different file.
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        assert_eq!(
            restored.atmosphere_model(),
            Some(AtmosphereModel::Titan),
            "the forced planet must be restored, not left at the previous world's value"
        );
        let restored_weather = restored.space_weather().expect("space weather restored");
        assert_eq!(restored_weather.f107.to_bits(), 182.0f64.to_bits());
        assert_eq!(restored_weather.f107_ref.to_bits(), 70.0f64.to_bits());
        assert_eq!(restored_weather.alpha.to_bits(), 0.018f64.to_bits());

        let again = restored.build_world_archive().expect("world archive again");
        assert_eq!(
            again.perturbations, loaded.perturbations,
            "the restored world must carry the same perturbation table"
        );
        assert_eq!(
            again.perturbations[0].config, flown,
            "the restored body must fly the saved configuration"
        );
        store.save("env-again", &again).expect("save again");
        let resaved = std::fs::read(root.join("env-again.mpsworld")).unwrap();
        assert_eq!(
            saved, resaved,
            "save -> load -> restore -> save must be byte-identical"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **"Never configured" is not "could not say"**: a current archive keeps the lost flag down.
    #[test]
    fn unconfigured_worlds_do_not_report_lost_environment_config() {
        use mps_formula::spaceflight::AtmosphereModel;

        let root = temp_root("unconfigured");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store
            .save("plain", &w.build_world_archive().expect("world archive"))
            .expect("save");
        let loaded = store.load("plain").expect("load");

        assert!(
            !loaded.environment_config_lost,
            "a v8 archive always has the environment section"
        );
        assert!(
            loaded.perturbations.is_empty(),
            "rich_world configures no body"
        );
        assert!(
            loaded.space_weather.is_none(),
            "the default is no solar-activity modulation"
        );
        assert!(
            loaded.atmosphere_model.is_none(),
            "the default is to infer the planet from the central body"
        );

        // And a restored world reports the same defaults: loading an archive with no environment
        // must not invent one, and must not keep the previous world's.
        let mut restored = CosmosWorld::new(config());
        restored.set_atmosphere_model(Some(AtmosphereModel::Mars));
        assert!(restored.set_space_weather(200.0, 70.0, 0.018));
        restored.restore_world(&loaded).expect("restore");
        assert!(restored.space_weather().is_none());
        assert!(restored.atmosphere_model().is_none());

        let _ = std::fs::remove_dir_all(&root);
    }

    /// **An old file cannot carry what did not exist yet**, and the decode has to say so instead of
    /// guessing (the version branches still read every section of the version they see).
    ///
    /// The v8 section was appended after the v7 tail, and the two v9 sections after the v8 one, so
    /// cutting tails off one version at a time leaves byte sequences that are exactly what that
    /// older writer produced - no byte in front of a cut moved. The test therefore walks
    /// v9 -> v8 -> v7, rewriting the version and the checksum each time, and asserts that (a) every
    /// older file still decodes, (b) the sections in front of each cut are untouched, and (c) each
    /// removed section reports "the file could not say" through its lost flag.
    #[test]
    fn older_archives_report_lost_sections() {
        let root = temp_root("v7env");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let mut archive = w.build_world_archive().expect("world archive");
        let system = archive.frames[0].id;
        archive.bodies[0].class = Some(BodyClass::Planet {
            system,
            class: PlanetClass::Barycenter,
        });
        store.save("v9", &archive).expect("save");
        let v9 = std::fs::read(root.join("v9.mpsworld")).unwrap();

        // The v9 tail comes first: a world with no controller and radio disabled writes exactly
        // four bytes (`flight_section(1) | flight_count(0) | radio_section(1) | enabled(0)`).
        // Cutting them off - and rewriting the version byte - leaves a byte sequence that is
        // exactly what a v8 writer produced for the same archive, because both v9 sections are
        // appended after every v8 byte.
        assert_eq!(
            &v9[v9.len() - 4..],
            &[1u8, 0, 1, 0],
            "the empty v9 sections are four bytes and are the tail"
        );
        let mut v8 = v9[..v9.len() - 4].to_vec();
        v8[4..6].copy_from_slice(&8u16.to_le_bytes());
        let v8 = reseal(v8);

        // A v8 file still decodes, and says that it could not carry the v9 configuration instead
        // of pretending no body was flying and radio was disabled.
        let as_v8 = decode_world(&v8).expect("a v8 archive must stay readable");
        assert!(
            as_v8.flight_controllers_lost,
            "v8 predates the flight-controller section"
        );
        assert!(
            as_v8.flight_controllers.is_empty(),
            "a v8 archive cannot carry a controller table"
        );
        assert!(as_v8.radio_config_lost, "v8 predates the radio section");
        assert_eq!(
            as_v8.radio, None,
            "a v8 archive cannot carry a radio sub-world"
        );
        // Everything in front of the v9 cut is read exactly as before.
        assert!(
            !as_v8.environment_config_lost,
            "the v8 environment section is still there"
        );
        assert_eq!(
            as_v8.bodies.len(),
            archive.bodies.len(),
            "body table intact"
        );
        assert_eq!(
            as_v8.frames.len(),
            archive.frames.len(),
            "frame table intact"
        );
        assert_eq!(as_v8.dt, archive.dt, "configuration intact");

        // A world that configures nothing writes exactly four bytes of v8 tail:
        // `env_section(1) | perturbation_count(0) | space_weather(0) | atmosphere_model(0)`.
        assert_eq!(
            &v8[v8.len() - 4..],
            &[1u8, 0, 0, 0],
            "the empty v8 section is four bytes and is the tail of a v8 stream"
        );
        let mut v7 = v8[..v8.len() - 4].to_vec();
        v7[4..6].copy_from_slice(&7u16.to_le_bytes());
        let v7 = reseal(v7);

        let old = decode_world(&v7).expect("a v7 archive must stay readable");
        assert!(
            old.environment_config_lost,
            "v7 predates the environment section"
        );
        assert!(
            old.perturbations.is_empty(),
            "a v7 archive cannot carry a perturbation table"
        );
        assert_eq!(old.space_weather, None, "a v7 archive cannot carry weather");
        assert_eq!(
            old.atmosphere_model, None,
            "a v7 archive cannot carry the planet override"
        );
        // Everything in front of the cut is read exactly as before: the anchor section, the class
        // section (which is v7's own) and the body / source tables.
        assert!(!old.body_class_lost, "the v7 class section is still there");
        assert_eq!(
            old.bodies[0].class,
            Some(BodyClass::Planet {
                system,
                class: PlanetClass::Barycenter,
            }),
            "dropping the v8 tail must not disturb the v7 class tail"
        );
        assert_eq!(old.bodies.len(), archive.bodies.len(), "body table intact");
        assert_eq!(old.frames.len(), archive.frames.len(), "frame table intact");
        assert_eq!(
            old.n_body.len(),
            archive.n_body.len(),
            "n-body table intact"
        );
        assert_eq!(
            old.celestials.len(),
            archive.celestials.len(),
            "celestial table intact"
        );
        assert_eq!(old.dt, archive.dt, "configuration intact");

        // The version contract itself: v9 is current, v1 stays the floor.
        assert_eq!(
            WORLD_ARCHIVE_VERSION, 9,
            "the flight-controller and radio sections are v9"
        );
        assert_eq!(
            WORLD_ARCHIVE_MIN_VERSION, 1,
            "v1 archives must stay readable: every added section is optional"
        );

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
    /// **Space weather and the perturbation table are cleared there too**, for exactly the same
    /// reason: they belong to the world that configured them, and a reused slot that kept them
    /// would fly the new scene's drag through the old scene's F10.7 - a silently wrong density and
    /// decay rate (the 2026-12-07 radio bug's class). Since v8 both *are* part of the archive, so
    /// this test restores an archive that carries none: the slot has to end up `None`, not at the
    /// previous world's setting. Unlike the Kahan half it is observable from here, through the
    /// world's own report accessors.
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

    /// The flight-controller **configuration** survives save -> load -> restore (v9), and the
    /// restored controller flies the body exactly as the saved one did.
    ///
    /// Before v9 a save silently dropped every controller, so a cold start turned a flying aircraft
    /// back into a falling rigid body - with no number reporting an error. The test pins:
    ///
    /// 1. the configuration comes back **field for field** (every `f64` compared by bits) together
    ///    with the body handle it was created for;
    /// 2. the **runtime** half is reset rather than restored: the pilot controls are zero and the
    ///    step counter starts over (the archive carries configuration only);
    /// 3. after re-sending the same controls, one controller step on the restored world reproduces
    ///    the saved world's body state bit for bit - i.e. the restored configuration is actually
    ///    wired into the flight model, not merely stored;
    /// 4. save -> load -> restore -> save is byte-identical (nothing was invented or reordered).
    #[test]
    fn flight_controller_config_survives_the_roundtrip() {
        use mps_cosmos::flight::{FlightConfig, FlightControls};
        use mps_formula::rotor::RotorParams;

        /// The small two-bladed tail rotor of the FFI flight fixture.
        fn tail_rotor() -> RotorParams {
            RotorParams {
                radius: 1.0,
                n_blades: 2,
                chord: 0.08,
                hinge_offset: 0.02,
                lift_slope: 2.0 * std::f64::consts::PI,
                zero_lift_alpha: 0.0,
                profile_cd0: 0.015,
                cd_k: 0.05,
            }
        }

        /// The rotor fixture at 40 rad/s, ISA sea-level density and `g = 9.81`: the configuration
        /// the FFI flight suite flies.
        fn flight_config() -> FlightConfig {
            FlightConfig {
                rotor: crate::rotor_fixtures::rotor(),
                tail_rotor: tail_rotor(),
                rotor_omega: 40.0,
                flat_plate_area: 0.0,
                tail_boom: 5.4,
                dt: 0.01,
                stations: 60,
                air_density: 1.225,
                gravity: 9.81,
            }
        }

        /// Every field of a rotor, compared by bits.
        fn assert_rotor(got: &RotorParams, want: &RotorParams, what: &str) {
            assert_eq!(got.radius.to_bits(), want.radius.to_bits(), "{what} radius");
            assert_eq!(got.n_blades, want.n_blades, "{what} blade count");
            assert_eq!(got.chord.to_bits(), want.chord.to_bits(), "{what} chord");
            assert_eq!(
                got.hinge_offset.to_bits(),
                want.hinge_offset.to_bits(),
                "{what} hinge offset"
            );
            assert_eq!(
                got.lift_slope.to_bits(),
                want.lift_slope.to_bits(),
                "{what} lift slope"
            );
            assert_eq!(
                got.zero_lift_alpha.to_bits(),
                want.zero_lift_alpha.to_bits(),
                "{what} zero-lift alpha"
            );
            assert_eq!(
                got.profile_cd0.to_bits(),
                want.profile_cd0.to_bits(),
                "{what} profile drag"
            );
            assert_eq!(got.cd_k.to_bits(), want.cd_k.to_bits(), "{what} cd_k");
        }

        /// Every field of a configuration, compared by bits.
        fn assert_config(got: &FlightConfig, want: &FlightConfig, what: &str) {
            assert_rotor(&got.rotor, &want.rotor, &format!("{what} main rotor"));
            assert_rotor(
                &got.tail_rotor,
                &want.tail_rotor,
                &format!("{what} tail rotor"),
            );
            assert_eq!(
                got.rotor_omega.to_bits(),
                want.rotor_omega.to_bits(),
                "{what} rotor speed"
            );
            assert_eq!(
                got.flat_plate_area.to_bits(),
                want.flat_plate_area.to_bits(),
                "{what} flat-plate area"
            );
            assert_eq!(
                got.tail_boom.to_bits(),
                want.tail_boom.to_bits(),
                "{what} tail boom"
            );
            assert_eq!(got.dt.to_bits(), want.dt.to_bits(), "{what} step dt");
            assert_eq!(got.stations, want.stations, "{what} stations");
            assert_eq!(
                got.air_density.to_bits(),
                want.air_density.to_bits(),
                "{what} air density"
            );
            assert_eq!(
                got.gravity.to_bits(),
                want.gravity.to_bits(),
                "{what} gravity"
            );
        }

        let root = temp_root("flight");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        let at = Vector::new(0.0, 0.0, 1000.0);
        let flown = w.insert_body(satellite_builder(800.0, at, Vector::ZERO, 1.0));
        let plain = w.insert_body(satellite_builder(900.0, at, Vector::ZERO, 1.5));
        let flight_cfg = flight_config();
        assert!(
            w.flight_controller_create(flown, flight_cfg),
            "the flight configuration must be accepted"
        );
        let controls = FlightControls {
            collective: 0.10,
            cyclic_lon: 0.002,
            cyclic_lat: -0.001,
            tail_collective: 0.05,
            throttle: 1.0,
        };
        assert!(
            w.flight_set_controls(flown, controls),
            "the pilot controls must be accepted"
        );
        // A non-trivial runtime state: three controller steps (counter 3) before the save.
        let last = w.flight_step(flown, 3).expect("the controller steps");
        assert_eq!(last.steps, 3);

        let archive = w.build_world_archive().expect("world archive");
        assert!(
            !archive.flight_controllers_lost,
            "a v9 archive always carries the section, even when it is empty"
        );
        assert_eq!(
            archive.flight_controllers.len(),
            1,
            "only the body that has a controller gets a record"
        );
        assert_eq!(
            archive.flight_controllers[0].handle, flown,
            "the record belongs to the body the controller was created for"
        );
        assert_config(
            &archive.flight_controllers[0].config,
            &flight_cfg,
            "saved controller",
        );

        store.save("flight", &archive).expect("save");
        let saved = std::fs::read(root.join("flight.mpsworld")).unwrap();
        assert_eq!(
            u16::from_le_bytes([saved[4], saved[5]]),
            9,
            "the written version number has to be 9"
        );

        let loaded = store.load("flight").expect("load");
        assert!(
            !loaded.flight_controllers_lost,
            "a v9 archive always has the flight section, even when it is empty"
        );
        assert_eq!(loaded.flight_controllers.len(), 1);
        assert_eq!(loaded.flight_controllers[0].handle, flown);
        assert_config(
            &loaded.flight_controllers[0].config,
            &flight_cfg,
            "loaded controller",
        );
        assert_eq!(
            loaded.radio, None,
            "a world that never enabled radio archives it disabled"
        );
        assert!(
            !loaded.radio_config_lost,
            "'radio disabled' is not 'the file could not say'"
        );

        // Restore into a world that is not the saved one.
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        assert!(
            restored.flight_controller_exists(flown),
            "the controller has to come back with the config it was created with"
        );
        assert!(
            !restored.flight_controller_exists(plain),
            "a body without a controller must not inherit one"
        );
        // Runtime state is reset, not restored: the archive carries configuration only.
        let controls_after = restored
            .flight_controls(flown)
            .expect("controller restored");
        assert_eq!(
            controls_after.collective, 0.0,
            "pilot controls are per-process input and restart at zero"
        );
        assert_eq!(controls_after.throttle, 0.0, "throttle restarts at zero");
        assert_eq!(controls_after.tail_collective, 0.0);

        // save -> load -> restore -> save must reproduce the file (taken before either world moves
        // again, so the comparison is of the *same* body state).
        let again = restored.build_world_archive().expect("world archive again");
        assert_eq!(
            again.flight_controllers, loaded.flight_controllers,
            "the restored world must carry the same controller table"
        );
        store.save("flight-again", &again).expect("save again");
        let resaved = std::fs::read(root.join("flight-again.mpsworld")).unwrap();
        assert_eq!(
            saved, resaved,
            "save -> load -> restore -> save must be byte-identical"
        );

        // The restored configuration is wired into the flight model: with the same controls, one
        // controller step on the restored world reproduces the saved world's step bit for bit.
        assert!(restored.flight_set_controls(flown, controls));
        assert!(w.flight_set_controls(flown, controls));
        let restored_report = restored
            .flight_step(flown, 1)
            .expect("the restored controller steps");
        assert_eq!(
            restored_report.steps, 1,
            "the step counter is runtime state and restarts at zero"
        );
        let original_report = w.flight_step(flown, 1).expect("the saved controller steps");
        assert_eq!(
            original_report.steps, 4,
            "the saved controller kept its counter"
        );
        assert_eq!(
            restored.body_translation(flown),
            w.body_translation(flown),
            "same configuration and geometry -> the same flown position, bit for bit"
        );
        assert_eq!(
            restored.body_rotation(flown),
            w.body_rotation(flown),
            "the flown attitude has to match as well"
        );
        assert_eq!(restored.body_linvel(flown), w.body_linvel(flown));
        assert_eq!(restored.body_angvel(flown), w.body_angvel(flown));

        let _ = std::fs::remove_dir_all(&root);
    }

    /// The radio sub-world's **configuration** survives save -> load -> restore (v9): the enabled
    /// flag, the wave speed, the transceiver table (every field, owner included) and the reflector
    /// table.
    ///
    /// Before v9 a save dropped all of it, so a cold start silently stopped every antenna and every
    /// reflection while the host believed propagation was running.
    #[test]
    fn radio_sub_world_survives_the_roundtrip() {
        use mps_cosmos::radio::RadioNode;

        let root = temp_root("radiotable");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        let ship = w.insert_body(satellite_builder(
            1.0,
            Vector::new(1.0e6, 0.0, 0.0),
            Vector::ZERO,
            0.1,
        ));
        let planet = w.insert_body(satellite_builder(5.0e24, Vector::ZERO, Vector::ZERO, 6.0e6));
        w.enable_radio();
        // A distinctive (but physical) speed, so a dropped / defaulted value is visible.
        w.radio_set_wave_speed(149_896_229.0);
        let owner_raw = ((ship.into_raw_parts().0 as u64) << 32) | (ship.into_raw_parts().1 as u64);
        let node = |id: u64, frequency: f64, owner_body: Option<u64>| RadioNode {
            id,
            pos: Vector::new(1.0e6, 2.0, -3.0),
            vel: Vector::new(0.0, 7500.0, 0.0),
            dir: Vector::new(0.0, 0.0, 1.0),
            frequency,
            power: 100.0,
            sensitivity: 1.0e-12,
            rx_gain: 2.5,
            tx_gain: 3.5,
            beam_angle: 0.25,
            rx_beam_angle: std::f64::consts::PI,
            owner_body,
        };
        w.radio_register_node(node(0x0123_4567_89AB_CDEF, 1.0e9, Some(owner_raw)));
        w.radio_register_node(node(7, 4.2e9, None));
        assert!(
            w.radio_add_reflector(planet, 6.371e6),
            "a live body can reflect"
        );
        assert_eq!(w.radio_node_count(), 2);
        assert_eq!(w.radio_reflector_count(), 1);

        let archive = w.build_world_archive().expect("world archive");
        let saved_radio = archive
            .radio
            .as_ref()
            .expect("an enabled sub-world has to be archived");
        assert!(
            !archive.radio_config_lost,
            "a v9 archive always carries the radio section, even when radio is disabled"
        );
        assert_eq!(saved_radio.nodes.len(), 2);
        assert_eq!(saved_radio.reflectors.len(), 1);
        assert_eq!(
            saved_radio.reflectors[0].handle, planet,
            "the reflector belongs to the body it was registered for"
        );

        store.save("radio", &archive).expect("save");
        let saved = std::fs::read(root.join("radio.mpsworld")).unwrap();
        assert_eq!(
            u16::from_le_bytes([saved[4], saved[5]]),
            9,
            "the written version number has to be 9"
        );

        let loaded = store.load("radio").expect("load");
        assert!(
            !loaded.radio_config_lost,
            "'radio enabled' is not 'the file could not say'"
        );
        let loaded_radio = loaded
            .radio
            .as_ref()
            .expect("the sub-world has to be archived");
        assert_eq!(
            loaded_radio, saved_radio,
            "the whole table comes back field for field (and in the same order)"
        );
        // Explicit per-field assertions on top of the derived equality, so a swapped pair inside
        // `ArchivedRadioNode::from_node` / `to_node` cannot hide behind an equally swapped decode.
        assert_eq!(loaded_radio.nodes[0].id, 0x0123_4567_89AB_CDEF);
        assert_eq!(
            loaded_radio.nodes[0].pos,
            Vector::new(1.0e6, 2.0, -3.0),
            "node position"
        );
        assert_eq!(
            loaded_radio.nodes[0].vel,
            Vector::new(0.0, 7500.0, 0.0),
            "node velocity"
        );
        assert_eq!(
            loaded_radio.nodes[0].dir,
            Vector::new(0.0, 0.0, 1.0),
            "node aiming direction"
        );
        assert_eq!(
            loaded_radio.nodes[0].frequency.to_bits(),
            1.0e9f64.to_bits(),
            "node frequency"
        );
        assert_eq!(loaded_radio.nodes[0].power.to_bits(), 100.0f64.to_bits());
        assert_eq!(
            loaded_radio.nodes[0].sensitivity.to_bits(),
            1.0e-12f64.to_bits()
        );
        assert_eq!(loaded_radio.nodes[0].rx_gain.to_bits(), 2.5f64.to_bits());
        assert_eq!(loaded_radio.nodes[0].tx_gain.to_bits(), 3.5f64.to_bits());
        assert_eq!(
            loaded_radio.nodes[0].beam_angle.to_bits(),
            0.25f64.to_bits()
        );
        assert_eq!(
            loaded_radio.nodes[0].rx_beam_angle.to_bits(),
            std::f64::consts::PI.to_bits()
        );
        assert_eq!(
            loaded_radio.nodes[0].owner_body,
            Some(owner_raw),
            "the antenna's owning body has to survive: it decides whether the ship occludes itself"
        );
        assert_eq!(
            loaded_radio.nodes[1].owner_body, None,
            "'no owner' has to stay 'no owner'"
        );
        assert_eq!(
            loaded_radio.nodes[1].frequency.to_bits(),
            4.2e9f64.to_bits()
        );
        assert_eq!(
            loaded_radio.wave_speed.to_bits(),
            149_896_229.0f64.to_bits(),
            "the wave speed has to survive: the default is not the saved propagation speed"
        );
        assert_eq!(
            loaded_radio.reflectors[0].radius.to_bits(),
            6.371e6f64.to_bits(),
            "the reflector radius"
        );

        // Restore into a world that has radio disabled and knows none of these bodies.
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        assert!(
            restored.radio_enabled(),
            "the archive enabled radio, so the restored world has to"
        );
        assert_eq!(restored.radio_node_count(), 2, "both antennas come back");
        assert_eq!(
            restored.radio_reflector_count(),
            1,
            "the reflector comes back"
        );
        assert_eq!(
            restored.radio_wave_speed().to_bits(),
            149_896_229.0f64.to_bits()
        );

        // The restored sub-world hashes back into the same archive: same nodes, same order, same
        // reflectors, same speed.
        let again = restored.build_world_archive().expect("world archive again");
        assert_eq!(
            again.radio, loaded.radio,
            "the restored world must carry the same radio sub-world"
        );
        store.save("radio-again", &again).expect("save again");
        let resaved = std::fs::read(root.join("radio-again.mpsworld")).unwrap();
        assert_eq!(
            saved, resaved,
            "save -> load -> restore -> save must be byte-identical"
        );

        let _ = std::fs::remove_dir_all(&root);
    }
}
