//! `mps_cosmos::domain_store` tests -- guarding the universe-domain file archive (section 7).
//!
//! Six assertion groups:
//!
//! 1. **Self-contained**: the archive carries topology/levels/names/sector metadata, so **an empty world** can rebuild the whole subtree;
//! 2. **Lossless**: encode -> decode -> bit-identical (f64 compared with `to_bits`), BigInt large indices and names included;
//! 3. **Space saving**: smaller than a naive fixed-width layout, and identity poses / zero origins / zero angular velocity / absent names really cost no bytes;
//! 4. **Determinism**: writing the same state twice produces identical bytes;
//! 5. **Corruption detection**: magic/version/checksum/truncation/trailing bytes all error out instead of returning half a world;
//! 6. **Absolute paths**: relative paths are always rejected, and a rejection **changes no** world state.
//!

#![cfg(test)]

mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::domain_store::{
        ArchivedBody, ArchivedFrame, DOMAIN_ARCHIVE_EXT, DOMAIN_ARCHIVE_MAGIC,
        DOMAIN_ARCHIVE_VERSION, DomainArchive, DomainStore, decode_archive,
    };
    use mps_cosmos::frames::{FrameId, FrameLevel};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::SectorIndex;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};
    use std::path::PathBuf;

    /// An isolated temporary directory (process id + counter so parallel tests do not collide).
    ///
    /// It lives under the workspace `target/` rather than `%TEMP%`: in some restricted environments the system temporary directory
    /// is not writable by this process (it yields `PermissionDenied`), while `target/` always is.
    fn temp_root(tag: &str) -> PathBuf {
        use std::sync::atomic::{AtomicU32, Ordering};
        static SEQ: AtomicU32 = AtomicU32::new(0);
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/domain_store_tests")
            .join(format!("{}_{}_{}", std::process::id(), tag, n));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    fn handle(idx: u32, generation: u32) -> RigidBodyHandle {
        RigidBodyHandle::from_raw_parts(idx, generation)
    }

    /// FNV-1a 64, the archive checksum. Reimplemented here on purpose: these tests
    /// hand-build an old (v4) archive, and the only legitimate way to do that is to
    /// recompute the checksum over the patched bytes.
    fn fnv1a64(bytes: &[u8]) -> u64 {
        let mut hash = 0xcbf2_9ce4_8422_2325u64;
        for b in bytes {
            hash ^= *b as u64;
            hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
        }
        hash
    }

    fn frame(id: u32, parent: Option<u32>, level: FrameLevel, name: Option<&str>) -> ArchivedFrame {
        ArchivedFrame {
            id: FrameId::from_index(id),
            parent: parent.map(FrameId::from_index),
            level: Some(level),
            name: name.map(str::to_owned),
            origin: Offset::new(id as f64 * 1.0e22, 0.0, 0.0),
            rotation: Rotation::IDENTITY,
            omega: Vector::ZERO,
            sector: None,
            anchor: None,
        }
    }

    /// A "content-rich" archive: 4 frames (domain/galaxy/sector/star) + one frame with a name and sector metadata.
    fn rich_archive() -> DomainArchive {
        let mut sector = frame(2, Some(1), FrameLevel::Sector, Some("Orion Arm Sector 0"));
        sector.sector = Some((SectorIndex::new(-3, 7, -1), 53));
        sector.rotation = Rotation::from_xyzw(0.1, 0.2, 0.3, 0.9);
        sector.omega = Vector::new(1.0e-4, -2.0e-4, 3.0e-4);
        DomainArchive {
            frame: FrameId::from_index(0),
            timestamp: 100_000_000,
            index: DomainIndex::new(3, -2, 7),
            edge_exp: 80,
            name: Some("Local Group".to_owned()),
            frames: vec![
                frame(0, None, FrameLevel::Domain, Some("Local Group")),
                frame(1, Some(0), FrameLevel::Galaxy, Some("Milky Way")),
                sector,
                frame(3, Some(2), FrameLevel::StellarSystem, Some("Sun")),
            ],
            bodies: vec![
                ArchivedBody {
                    handle: handle(0, 1),
                    frame: FrameId::from_index(3),
                    position: Position::new(1.0e11, 2.0e11, 3.0e11),
                    velocity: Vector::new(1.0, 2.0, 3.0),
                    // Non-zero so the v5 angular-velocity section is actually exercised.
                    angular_velocity: Vector::new(-1.0e-5, 2.0e-5, -3.0e-5),
                    body_type: RigidBodyType::Dynamic,
                    class: None,
                },
                ArchivedBody {
                    handle: handle(5, 2),
                    frame: FrameId::from_index(2),
                    position: Position::new(-1.0, -2.0, -3.0),
                    velocity: Vector::ZERO,
                    angular_velocity: Vector::ZERO,
                    body_type: RigidBodyType::Fixed,
                    class: None,
                },
            ],
            angular_velocity_lost: false,
            anchor_rounding_m: 0.0,
            body_class_lost: false,
        }
    }

    // ------------------------------------------------ 2. Lossless

    /// Encode -> decode must return the same archive bit for bit (f64 compared with `to_bits`).
    #[test]
    fn roundtrip_is_bit_exact() {
        let root = temp_root("roundtrip");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        store.save(&a).expect("save");
        let b = store.load(&a.index, a.edge_exp).expect("load");

        assert_eq!(b.frame, a.frame);
        assert_eq!(b.index, a.index);
        assert_eq!(b.edge_exp, a.edge_exp);
        assert_eq!(b.name, a.name, "domain name");

        assert_eq!(b.frames.len(), a.frames.len());
        for (x, y) in b.frames.iter().zip(a.frames.iter()) {
            assert_eq!(x.id, y.id);
            assert_eq!(x.parent, y.parent, "parent frame (topology)");
            assert_eq!(x.level, y.level, "level");
            assert_eq!(x.name, y.name, "name");
            assert_eq!(x.sector, y.sector, "sector metadata");
            assert_eq!(x.origin.xyz().0.to_bits(), y.origin.xyz().0.to_bits());
            assert_eq!(x.rotation.x.to_bits(), y.rotation.x.to_bits());
            assert_eq!(x.rotation.w.to_bits(), y.rotation.w.to_bits());
            assert_eq!(x.omega.x.to_bits(), y.omega.x.to_bits());
        }
        assert_eq!(b.bodies.len(), a.bodies.len());
        for (x, y) in b.bodies.iter().zip(a.bodies.iter()) {
            assert_eq!(x.handle, y.handle);
            assert_eq!(x.frame, y.frame, "which frame the body hangs under");
            assert_eq!(x.body_type, y.body_type);
            assert_eq!(x.position.xyz().0.to_bits(), y.position.xyz().0.to_bits());
            assert_eq!(x.velocity.z.to_bits(), y.velocity.z.to_bits());
            // v5: the angular velocity is part of the state and must round trip
            // bit-for-bit. A lossy tail here silently stops every rotating body.
            assert_eq!(
                x.angular_velocity.x.to_bits(),
                y.angular_velocity.x.to_bits(),
                "body angular velocity x"
            );
            assert_eq!(
                x.angular_velocity.y.to_bits(),
                y.angular_velocity.y.to_bits(),
                "body angular velocity y"
            );
            assert_eq!(
                x.angular_velocity.z.to_bits(),
                y.angular_velocity.z.to_bits(),
                "body angular velocity z"
            );
        }
        assert!(
            !b.angular_velocity_lost,
            "a freshly written archive must carry the angular-velocity section"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// BigInt indices (far beyond i128) round trip bit for bit too -- an archive must not squeeze "the infinite" back into 128 bits.
    #[test]
    fn huge_bigint_index_roundtrips() {
        let root = temp_root("bigint");
        let store = DomainStore::new(&root);
        let mut a = rich_archive();
        a.index = DomainIndex::new(
            num_bigint::BigInt::from(1) << 300u32,
            -(num_bigint::BigInt::from(2) << 200u32),
            num_bigint::BigInt::from(0),
        );
        let index = a.index.clone();
        store.save(&a).expect("save");
        let b = store.load(&index, a.edge_exp).expect("load");
        assert_eq!(b.index, index, "2^300 must come back unchanged");
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 3. Space saving

    /// Smaller than a naive fixed-width layout, and **omitted fields really cost no bytes**.
    ///
    /// It is quantified by "fill a default with its true value and the size must grow by exactly the known byte count": origin 24, pose 32,
    /// angular velocity 24, name 1+3. This is harder than "saves some percent" -- it pins **which fields and**
    /// **how many bytes each**.
    #[test]
    fn archive_is_compact_and_omits_defaults() {
        let root = temp_root("compact");
        let store = DomainStore::new(&root);

        let bare = DomainArchive {
            frame: FrameId::from_index(0),
            timestamp: 0,
            index: DomainIndex::new(0, 0, 0),
            edge_exp: 80,
            name: None,
            frames: vec![ArchivedFrame {
                id: FrameId::from_index(0),
                parent: None,
                level: Some(FrameLevel::Domain),
                name: None,
                origin: Offset::ZERO,
                rotation: Rotation::IDENTITY,
                omega: Vector::ZERO,
                sector: None,
                anchor: None,
            }],
            bodies: vec![],
            angular_velocity_lost: false,
            anchor_rounding_m: 0.0,
            body_class_lost: false,
        };
        let stats = store.save(&bare).expect("save bare");
        assert!(
            stats.bytes < stats.naive_bytes,
            "must be smaller than the naive layout: {} vs {}",
            stats.bytes,
            stats.naive_bytes
        );
        assert!(
            stats.saved_ratio() > 0.40,
            "should save at least 40%: got {:.1}%",
            stats.saved_ratio() * 100.0
        );

        let mut fat = bare.clone();
        fat.frames[0].origin = Offset::new(1.0, 0.0, 0.0);
        fat.frames[0].rotation = Rotation::from_xyzw(0.0, 0.0, 0.0, 1.0 + f64::EPSILON);
        fat.frames[0].omega = Vector::new(1.0, 0.0, 0.0);
        fat.frames[0].name = Some("abc".to_owned());
        let fat_stats = store.save(&fat).expect("save fat");
        assert_eq!(
            fat_stats.bytes - stats.bytes,
            24 + 32 + 24 + 1 + 3,
            "origin 24 + pose 32 + angular velocity 24 + name length prefix 1 + 3 bytes"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 4. Determinism

    /// Writing the same state twice must produce identical bytes (otherwise an archive cannot be diffed or used as a fixture).
    #[test]
    fn archive_is_deterministic() {
        let root = temp_root("determinism");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        store.save(&a).expect("save 1");
        let first = std::fs::read(store.archive_path(&a.index, a.edge_exp).unwrap()).unwrap();
        store.save(&a).expect("save 2");
        let second = std::fs::read(store.archive_path(&a.index, a.edge_exp).unwrap()).unwrap();
        assert_eq!(first, second, "the two writes must be byte-identical");
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 5. Corruption detection

    /// Magic / version / checksum / truncation / extra bytes -- all `InvalidData`.
    #[test]
    fn corrupt_archives_are_rejected() {
        let root = temp_root("corrupt");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        store.save(&a).expect("save");
        let good = std::fs::read(store.archive_path(&a.index, a.edge_exp).unwrap()).unwrap();

        let mut bad = good.clone();
        bad[0] ^= 0xFF;
        assert!(decode_archive(&bad).is_err(), "bad magic");

        let mut bad = good.clone();
        bad[4] = 0xFF;
        assert!(decode_archive(&bad).is_err(), "bad version");

        let mut bad = good.clone();
        let last = bad.len() - 1;
        bad[last] ^= 0x01;
        assert!(
            decode_archive(&bad).is_err(),
            "checksum must catch a bit flip"
        );

        assert!(decode_archive(&good[..10]).is_err(), "truncated header");
        assert!(
            decode_archive(&good[..good.len() - 1]).is_err(),
            "truncated body"
        );

        let mut extra = good.clone();
        extra.push(0);
        assert!(decode_archive(&extra).is_err(), "trailing bytes");

        assert_eq!(DOMAIN_ARCHIVE_MAGIC, 0x4453_504D);
        assert_eq!(
            DOMAIN_ARCHIVE_VERSION, 7,
            "v4 = v2 topology/name + i64 microsecond timestamp; v5 adds the optional \
             body angular-velocity section; v6 adds the optional exact frame anchor; \
             v7 adds the optional body-class section"
        );
        assert_eq!(
            mps_cosmos::domain_store::DOMAIN_ARCHIVE_MIN_VERSION,
            4,
            "v4 archives must stay readable (no angular-velocity section)"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 6. Paths

    /// The file name is derived deterministically from the index, stays inside the root, and `exists`/`remove` are self-consistent.
    #[test]
    fn archive_path_is_deterministic_and_contained() {
        let root = temp_root("path");
        let store = DomainStore::new(&root);
        let index = DomainIndex::new(3, -2, 7);
        let path = store.archive_path(&index, 80).unwrap();
        assert_eq!(
            path.file_name().unwrap().to_str().unwrap(),
            format!("80_3_-2_7.{DOMAIN_ARCHIVE_EXT}")
        );
        assert!(path.starts_with(&root), "it must stay inside the root");
        assert!(!store.exists(&index, 80), "not written yet");
        let a = DomainArchive {
            frame: FrameId::from_index(0),
            timestamp: 0,
            index: index.clone(),
            edge_exp: 80,
            name: None,
            frames: vec![],
            bodies: vec![],
            angular_velocity_lost: false,
            anchor_rounding_m: 0.0,
            body_class_lost: false,
        };
        store.save(&a).expect("save");
        assert!(store.exists(&index, 80));
        assert!(
            store.remove(&index, 80).unwrap(),
            "the first remove succeeds"
        );
        assert!(
            !store.remove(&index, 80).unwrap(),
            "the second is already NotFound"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **Relative paths are always rejected**: a relative path drifts with the process working directory.
    #[test]
    fn relative_storage_paths_are_rejected() {
        let root = temp_root("relative");
        let store = DomainStore::new(&root);
        let a = rich_archive();

        for rel in ["x.mpsdom", "target/x.mpsdom", "./x.mpsdom"] {
            let err = store
                .save_archive_to(std::path::Path::new(rel), &a)
                .expect_err("relative path must be rejected");
            assert_eq!(err.kind(), std::io::ErrorKind::InvalidInput, "{rel}");
            assert!(
                store.load_archive_from(std::path::Path::new(rel)).is_err(),
                "{rel} must be rejected on read too"
            );
        }
        assert!(
            DomainStore::ensure_absolute(std::path::Path::new("")).is_err(),
            "empty path"
        );
        assert!(DomainStore::ensure_absolute(&root.join("ok.mpsdom")).is_ok());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// `save_archive_to` / `load_archive_from` use the path the caller gives (any file name / depth).
    #[test]
    fn save_to_and_load_from_honour_the_given_path() {
        let root = temp_root("explicit");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        let path = root.join("a/b/c/custom-name.bin");
        let stats = store.save_archive_to(&path, &a).expect("save_archive_to");
        assert!(stats.bytes > 0);
        assert!(path.is_file(), "the custom path must really be written");
        let b = store.load_archive_from(&path).expect("load_archive_from");
        assert_eq!(b.frames.len(), a.frames.len());
        assert_eq!(b.index, a.index);
        assert!(store.remove_at(&path).unwrap(), "remove_at");
        assert!(!path.exists());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Reading a non-existent archive -> `NotFound`.
    #[test]
    fn loading_a_missing_archive_is_not_found() {
        let root = temp_root("missing");
        let store = DomainStore::new(&root);
        let err = store
            .load(&DomainIndex::new(1, 2, 3), 80)
            .expect_err("no such archive");
        assert_eq!(err.kind(), std::io::ErrorKind::NotFound);
    }

    // ------------------------------------------------ 1. Self-contained: rebuild from an empty world

    /// Build a world with a hierarchy (domain -> galaxy -> sector -> star) and names.
    fn layered_world() -> (CosmosWorld, FrameId) {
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
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(1, 2, 3),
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
                mps_cosmos::sector::SectorLattice::new(53).unwrap(),
                SectorIndex::new(-3, 7, -1),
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

        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1)
            .angvel(Vector::new(0.11, -0.23, 0.37));
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, star, Position::new(1.0e11, 2.0, 3.0))
            .expect("assign");
        w.domain_register(domain).expect("register");
        (w, domain)
    }

    /// An existing domain anchor with the matching lattice index can rebuild missing descendants
    /// (names, levels, parent relations, sector metadata) and restore bodies from the archive.
    ///
    /// This is the guard for the requirement that "the archive also carries hierarchical data such as galaxy/sector names".
    #[test]
    fn archive_rebuilds_missing_subtree_under_an_existing_anchor() {
        let root = temp_root("selfcontained");
        let (mut src, domain) = layered_world();
        let archive = src.build_domain_archive(domain).expect("build");
        // The archive should hold four levels: domain / galaxy / sector / star.
        assert_eq!(archive.frames.len(), 4, "4 frames in the domain subtree");
        assert_eq!(archive.name.as_deref(), Some("Local Group"), "domain name");
        let names: Vec<_> = archive
            .frames
            .iter()
            .filter_map(|f| f.name.clone())
            .collect();
        assert!(names.contains(&"Milky Way".to_owned()), "galaxy name");
        assert!(
            names.contains(&"Orion Arm Sector 0".to_owned()),
            "sector name"
        );
        assert!(names.contains(&"Sun".to_owned()), "star name");
        assert!(
            archive
                .frames
                .iter()
                .any(|f| f.sector == Some((SectorIndex::new(-3, 7, -1), 53))),
            "sector metadata must reach the archive"
        );

        let path = root.join("sub.mpsdom");
        src.domain_archive_to(domain, &path).expect("archive");
        assert_eq!(
            src.domain_is_loaded(domain),
            Some(false),
            "archiving means unloaded"
        );

        // Target world: it has the matching domain anchor and **none of the other frames**.
        let mut dst = CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        });
        let universe = dst
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let d2 = dst
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(1, 2, 3),
            )
            .unwrap();
        assert_eq!(
            d2, domain,
            "the index must match, otherwise the archive cannot be restored"
        );
        // The bodies must exist first too (bodies do not belong to the frame graph, so they cannot be rebuilt).
        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = dst.insert_body(b);
        dst.domain_register(d2).expect("register");

        dst.domain_restore_from(d2, &path).expect("restore");

        // The frames were created on demand, and the name/level/parent/sector metadata all came back.
        let g = dst.frames().graph();
        assert_eq!(g.len(), 5, "universe + 4 frames of the domain subtree");
        let galaxy = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.name()) == Some("Milky Way"))
            .expect("Milky Way must be rebuilt");
        assert_eq!(
            g.frame(galaxy).unwrap().level(),
            Some(FrameLevel::Galaxy),
            "the level must come back"
        );
        assert_eq!(
            g.frame(galaxy).unwrap().parent(),
            Some(d2),
            "the parent must come back"
        );
        let sector = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.name()) == Some("Orion Arm Sector 0"))
            .expect("the sector name must be rebuilt");
        assert_eq!(
            g.frame(sector).unwrap().sector(),
            Some((SectorIndex::new(-3, 7, -1), 53)),
            "sector lattice metadata must come back"
        );
        // The body is attached to the star frame and its in-frame coordinates come back bit for bit.
        let st = dst.frames().state(h).expect("framed").position();
        assert_eq!(st.xyz().0.to_bits(), 1.0e11f64.to_bits());
        assert!(
            dst.bodies().get(h).unwrap().is_dynamic(),
            "body type restored"
        );
        assert_eq!(dst.domain_is_loaded(d2), Some(true));
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn domain_restore_requires_an_existing_anchor_and_leaves_world_unchanged() {
        let root = temp_root("missing_anchor");
        let archive = rich_archive();
        let path = root.join("sub.mpsdom");
        DomainStore::new(&root).save(&archive).expect("archive");
        let mut target = CosmosWorld::new(CosmosWorldConfig::default());
        assert!(target.domain_restore_from(archive.frame, &path).is_err());
        assert!(target.frames().graph().is_empty());
        assert_eq!(target.bodies().len(), 0);
        assert_eq!(target.domain_unloaded_count(), 0);
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn domain_decode_rejects_missing_parent_reference() {
        let root = temp_root("bad_parent");
        let mut archive = rich_archive();
        archive.frames[1].parent = Some(FrameId::from_index(77));
        let store = DomainStore::new(&root);
        store
            .save(&archive)
            .expect("write syntactically valid bytes");
        assert!(store.load(&archive.index, archive.edge_exp).is_err());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The domain frame index in the archive differs from the requested frame -> reject (so an A-domain archive cannot be loaded into domain B).
    #[test]
    fn restoring_a_mismatched_frame_is_rejected() {
        let root = temp_root("mismatch");
        let store = DomainStore::new(&root);
        let mut a = rich_archive();
        a.frame = FrameId::from_index(0);
        a.index = DomainIndex::new(9, 9, 9);
        store.save(&a).expect("save");

        let mut w = CosmosWorld::new(CosmosWorldConfig::default());
        let universe = w
            .frames_mut()
            .graph_mut()
            .add_root_leveled(FrameLevel::Universe);
        let _a = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(0, 0, 0),
            )
            .unwrap();
        let b = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(9, 9, 9),
            )
            .unwrap();
        w.domain_register(b).unwrap();
        assert!(
            w.domain_restore(b, &store).is_err(),
            "a mismatched frame index must be rejected"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// World-level closed loop (in place): archive -> restore gives a bit-identical state.
    #[test]
    fn world_archive_and_restore_roundtrip_in_place() {
        let root = temp_root("world");
        let store = DomainStore::new(&root);
        let (mut w, domain) = layered_world();
        let h = w.frames().framed_handles()[0];
        for _ in 0..5 {
            w.step(1.0);
        }
        let before_pos = w.frames().state(h).unwrap().position();
        let before_vel = w.frames().state(h).unwrap().velocity;
        let before_angvel = w.bodies().get(h).unwrap().angvel();
        assert_ne!(
            before_angvel,
            Vector::ZERO,
            "precondition: the archived body is spinning"
        );

        let stats = w.domain_archive(domain, &store).expect("archive");
        assert!(stats.bytes > 0);
        assert_eq!(w.domain_is_loaded(domain), Some(false));
        assert!(!w.bodies().get(h).unwrap().is_dynamic(), "unload freezes");

        w.domain_restore(domain, &store).expect("restore");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
        assert_eq!(
            w.frames().state(h).unwrap().position().xyz().0.to_bits(),
            before_pos.xyz().0.to_bits(),
            "in-frame coordinates restored bit for bit"
        );
        assert_eq!(
            w.frames().state(h).unwrap().velocity.y.to_bits(),
            before_vel.y.to_bits()
        );
        assert!(
            w.bodies().get(h).unwrap().is_dynamic(),
            "body type restored"
        );
        // v5: the spin must come back bit-for-bit. Until v5 the archive had no
        // angular-velocity field at all, so this assertion used to pin the loss
        // (`angvel == ZERO` with a "compatibility default" comment) — i.e. the
        // round trip silently stopped every rotating body in the domain.
        let after_angvel = w.bodies().get(h).unwrap().angvel();
        for (axis, got, want) in [
            ("x", after_angvel.x, before_angvel.x),
            ("y", after_angvel.y, before_angvel.y),
            ("z", after_angvel.z, before_angvel.z),
        ] {
            assert_eq!(
                got.to_bits(),
                want.to_bits(),
                "body angular velocity {axis} must survive archive -> restore"
            );
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// World level: `domain_archive_to` takes an absolute path; a relative path is rejected **and does not change the unloaded state**.
    #[test]
    fn world_archive_to_absolute_path() {
        let root = temp_root("world_abs");
        let path = root.join("dom.mpsdom");
        let (mut w, domain) = layered_world();

        let rel = std::path::Path::new("relative-only.mpsdom");
        assert!(w.domain_archive_to(domain, rel).is_err());
        assert_eq!(
            w.domain_is_loaded(domain),
            Some(true),
            "a rejected path must not leave the domain unloaded"
        );

        let stats = w.domain_archive_to(domain, &path).expect("archive_to");
        assert!(stats.bytes > 0);
        assert!(path.is_file());
        assert_eq!(w.domain_is_loaded(domain), Some(false));

        w.domain_restore_from(domain, &path).expect("restore_from");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 7. Universe timestamp

    /// When archiving fails the domain must stay loaded: the unload is only allowed after a successful write.
    #[test]
    fn failed_archive_write_does_not_unload_domain() {
        let root = temp_root("write_failure");
        std::fs::create_dir_all(&root).expect("test root");
        let blocked_root = root.join("blocked-root");
        std::fs::write(&blocked_root, b"file blocks archive directory").expect("blocker");
        let store = DomainStore::new(&blocked_root);
        let (mut w, domain) = layered_world();

        let err = w
            .domain_archive(domain, &store)
            .expect_err("a file cannot be used as the archive directory");
        assert!(matches!(err, mps_cosmos::domain_store::StoreError::Io(_)));
        assert_eq!(
            w.domain_is_loaded(domain),
            Some(true),
            "failed archive write must not unload the domain"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// The timestamp only moves forward when it **really advances**: a skipped step must not consume time.
    #[test]
    fn timestamp_advances_only_on_real_steps() {
        use mps_cosmos::world::StepResult;
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            dt: 1.0,
            ..CosmosWorldConfig::default()
        });
        assert_eq!(w.timestamp(), 0, "initial instant");
        for expect in 1..=3 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
            assert_eq!(
                w.timestamp(),
                expect as i64 * 1_000_000,
                "each step advances by dt"
            );
        }
        // A skipped step does not advance time.
        assert!(matches!(w.step(f64::NAN), StepResult::Skipped(_)));
        assert!(matches!(w.step(0.0), StepResult::Skipped(_)));
        assert!(matches!(w.step(-1.0), StepResult::Skipped(_)));
        assert_eq!(w.timestamp(), 3_000_000, "Skipped consumes no time");
        // Set the clock: it only changes the label.
        w.set_timestamp(1_000_000_000);
        assert_eq!(w.timestamp(), 1_000_000_000, "1e3 s = 1e9 µs");
        assert_eq!(w.time_seconds(), 1000.0);
        // Scale conversion: a non-finite dt does not advance time and an oversized dt saturates instead of wrapping.
        assert_eq!(
            mps_cosmos::world::micros_from_seconds(f64::INFINITY),
            0,
            "non-finite dt"
        );
        assert_eq!(
            mps_cosmos::world::micros_from_seconds(1e300),
            i64::MAX,
            "an oversized dt must saturate"
        );
        assert_eq!(
            mps_cosmos::world::micros_from_seconds(0.5),
            500_000,
            "sub-second"
        );
    }

    /// The archive records the instant it was taken; reading it reports the gap and does **not** silently catch up.
    #[test]
    fn archive_records_time_and_restore_reports_gap() {
        let root = temp_root("timestamp");
        let path = root.join("dom.mpsdom");
        let (mut w, domain) = layered_world();

        for _ in 0..5 {
            w.step(1.0);
        }
        assert_eq!(w.timestamp(), 5_000_000);
        w.domain_archive_to(domain, &path).expect("archive");

        // The world keeps running for 10 seconds (the domain is unloaded).
        for _ in 0..10 {
            w.step(1.0);
        }
        assert_eq!(w.timestamp(), 15_000_000);

        let report = w.domain_restore_from(domain, &path).expect("restore");
        assert_eq!(report.archive_micros, 5_000_000, "archive instant");
        assert_eq!(report.world_micros, 15_000_000, "world now");
        assert_eq!(report.gap_micros, 10_000_000, "the gap is 10 seconds");
        assert!(!report.caught_up, "read only, no catch-up");
        assert_eq!(report.catch_up_steps, 0);
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Catch-up pushes the domain to the world's present: bit-identical to a reference world that "stayed online".
    ///
    /// It pins the **semantic correctness** of catch-up, not merely "the step count is non-zero": after unload -> keep
    /// running -> load -> catch up, the position must equal that of the same domain that was **never unloaded**.
    #[test]
    fn catch_up_matches_an_always_online_world() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let root = temp_root("catchup");
        let path = root.join("dom.mpsdom");
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;

        // Two copies of the same world: one stays online, one is unloaded mid-flight.
        let build = || {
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
            let domain = w
                .frames_mut()
                .graph_mut()
                .add_domain(
                    universe,
                    DomainLattice::default_domain(),
                    DomainIndex::new(7, 8, 9),
                )
                .unwrap();
            let star = w
                .frames_mut()
                .graph_mut()
                .add_child_leveled(
                    domain,
                    Offset::new(1.0e11, 0.0, 0.0),
                    None,
                    Vector::ZERO,
                    FrameLevel::StellarSystem,
                )
                .unwrap();
            // The celestial source makes only this body feel it -> freezing out-of-domain bodies does not affect the result.
            let mut src = CelestialSource::new(
                get_celestial_body(CelestialBodyId::Earth),
                get_celestial_body(CelestialBodyId::Earth).max_degree,
            );
            src.position = Vector::ZERO;
            w.add_celestial(src);
            let mut b = satellite_builder(
                1000.0,
                Vector::ZERO,
                Vector::new(0.0, (gm / 7.0e6).sqrt(), 0.0),
                0.1,
            );
            b = b.gravity_scale(0.0);
            let h = w.insert_body(b);
            w.assign_frame_local(h, star, Position::new(7.0e6, 0.0, 0.0))
                .expect("assign");
            w.domain_register(domain).unwrap();
            (w, domain, h)
        };

        let (mut online, _, h_online) = build();
        for _ in 0..20 {
            online.step(1.0);
        }
        let want = online.frames().state(h_online).unwrap().position();

        let (mut offline, domain, h) = build();
        for _ in 0..5 {
            offline.step(1.0);
        }
        offline.domain_archive_to(domain, &path).expect("archive");
        for _ in 0..15 {
            offline.step(1.0);
        }
        assert_eq!(
            offline.timestamp(),
            20_000_000,
            "both timelines align on the same instant"
        );

        let report = offline
            .domain_restore_and_catch_up_from(domain, &path)
            .expect("restore+catch_up");
        assert_eq!(report.archive_micros, 5_000_000);
        assert_eq!(report.world_micros, 20_000_000);
        assert_eq!(report.gap_micros, 15_000_000, "the gap is 15 seconds");
        assert!(report.caught_up, "it should catch up");
        assert_eq!(
            report.catch_up_steps, 15,
            "a 1 s step covers 15 s in 15 steps"
        );
        assert_eq!(
            offline.timestamp(),
            20_000_000,
            "catch-up consumes the backlog without advancing the world clock"
        );

        let got = offline.frames().state(h).unwrap().position();
        assert_eq!(
            got.xyz().0.to_bits(),
            want.xyz().0.to_bits(),
            "after catch-up x must be bit-identical to the always-online world: got {:.6e}, want {:.6e}",
            got.xyz().0,
            want.xyz().0
        );
        assert_eq!(got.xyz().1.to_bits(), want.xyz().1.to_bits(), "y");
        assert_eq!(got.xyz().2.to_bits(), want.xyz().2.to_bits(), "z");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **Catch-up must not stop out-of-domain bodies for good**.
    ///
    /// To avoid "accidentally stepping other domains", `domain_catch_up` temporarily freezes out-of-domain dynamic bodies as `Fixed`.
    /// Rapier's `set_body_type(Fixed)` does `self.vels = zero()` outright -- restoring only the body type
    /// would leave the out-of-domain bodies **that carry no frame** permanently stalled: they have no `FrameScope` entry
    /// and no later path rebuilds their velocity, so gravity re-accelerates them from 0 and the orbit shape is entirely wrong.
    ///
    /// The criterion here is "the velocity is bit-identical", not "the velocity is non-zero" -- the latter is too weak, since a
    /// re-accelerated body is non-zero as well.
    #[test]
    fn catch_up_does_not_stop_bodies_outside_the_domain() {
        use mps_cosmos::bodies::satellite_builder;
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let root = temp_root("catchup_vel");
        let path = root.join("dom.mpsdom");
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;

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
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(7, 8, 9),
            )
            .unwrap();
        let star = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                domain,
                Offset::new(1.0e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let mut earth = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        earth.frame = Some(star);
        w.add_celestial(earth);
        // One body inside the domain (the movers for catch-up).
        let inside = w.insert_body(satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, gm.sqrt() / 7.0e6f64.sqrt(), 0.0),
            1.0,
        ));
        w.assign_frame_local(inside, star, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();
        // One dynamic body **outside** the domain with no frame (the key: it has no FrameScope entry).
        let outside = w.insert_body(satellite_builder(
            500.0,
            Vector::new(5.0e11, 0.0, 0.0),
            Vector::new(123.0, -456.0, 789.0),
            0.5,
        ));
        w.domain_register(domain).unwrap();
        w.domain_unload(domain).unwrap();

        let before = w.bodies().get(outside).unwrap();
        let (vx, vy, vz) = (before.linvel().x, before.linvel().y, before.linvel().z);
        let (wx, wy, wz) = (before.angvel().x, before.angvel().y, before.angvel().z);
        assert_ne!(vx, 0.0, "precondition: the outside body is moving");

        // Read the archive and catch up over a large gap.
        w.domain_restore_and_catch_up_from(domain, &path).ok();
        if w.domain_is_loaded(domain) == Some(false) {
            w.domain_load(domain).unwrap();
        }
        let outcome = w.domain_catch_up(domain, 60_000_000).expect("catch up");
        assert!(outcome.moved(), "precondition: catch-up actually stepped");

        let after = w.bodies().get(outside).unwrap();
        assert_eq!(
            after.linvel().x.to_bits(),
            vx.to_bits(),
            "linear velocity x must survive catch-up bit-for-bit"
        );
        assert_eq!(
            after.linvel().y.to_bits(),
            vy.to_bits(),
            "linear velocity y"
        );
        assert_eq!(
            after.linvel().z.to_bits(),
            vz.to_bits(),
            "linear velocity z"
        );
        assert_eq!(
            after.angvel().x.to_bits(),
            wx.to_bits(),
            "angular velocity x must survive catch-up"
        );
        assert_eq!(
            after.angvel().y.to_bits(),
            wy.to_bits(),
            "angular velocity y"
        );
        assert_eq!(
            after.angvel().z.to_bits(),
            wz.to_bits(),
            "angular velocity z"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **Archiving an already-unloaded domain must store the original body type, not `Fixed`**.
    ///
    /// `domain_unload` freezes the domain's dynamic bodies as `Fixed`. But "unload -> archive" can be called repeatedly
    /// (that is how `DomainStore` is used: unload to free memory, then write to disk). From the second call on the live bodies
    /// are all `Fixed`, so reading them to write the archive would treat freezing as the definition -> after a restore the whole
    /// domain's celestials stand still forever, with no error at all.
    ///
    /// The truth lives in `DomainCache` (which stores the body type from **before** the unload).
    #[test]
    fn re_archiving_an_unloaded_domain_keeps_the_original_body_type() {
        use mps_cosmos::bodies::satellite_builder;
        use rapier3d::prelude::RigidBodyType;

        let root = temp_root("rearchive");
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
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(3, 3, 3),
            )
            .unwrap();
        let h = w.insert_body(satellite_builder(
            800.0,
            Vector::ZERO,
            Vector::new(0.0, 7500.0, 0.0),
            1.2,
        ));
        w.assign_frame_local(h, domain, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();
        w.domain_register(domain).unwrap();

        // First call: archive before unloading (the body type is correct).
        w.domain_unload(domain).unwrap();
        let first = w.build_domain_archive(domain).expect("archive #1");
        assert_eq!(
            first.bodies[0].body_type,
            RigidBodyType::Dynamic,
            "the first archive must record the real type"
        );

        // Second call: the domain is **already** unloaded (the live body is `Fixed`), archive once more.
        assert_eq!(
            w.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Fixed,
            "precondition: the live body is frozen"
        );
        let second = w.build_domain_archive(domain).expect("archive #2");
        assert_eq!(
            second.bodies[0].body_type,
            RigidBodyType::Dynamic,
            "re-archiving a frozen domain must still record the ORIGINAL type, not `Fixed`"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **The domain archive must carry the body spin, and say when it cannot.**
    ///
    /// `domain_store` used to archive position + velocity and nothing else, so
    /// "unload -> archive -> load" restored every body with `angvel = 0` and
    /// reported success — a rotating system came back frozen, with no numeric
    /// error anywhere (the orbit shape barely moves; torque coupling does the
    /// damage later). v5 adds an optional angular-velocity section; a v4 archive
    /// (which cannot carry it) must surface `angular_velocity_lost` instead.
    #[test]
    fn domain_restore_preserves_angular_velocity_and_flags_a_v4_archive() {
        let root = temp_root("angvel_archive");
        let store = DomainStore::new(&root);
        let (mut w, domain) = layered_world();
        let h = w.frames().framed_handles()[0];
        // A spin no integration step produced, so the assertion measures the
        // archive and not the dynamics.
        let spin = Vector::new(0.11, -0.23, 0.37);
        assert!(w.set_body_angvel(h, spin), "precondition: body exists");

        let archive = w.build_domain_archive(domain).expect("build archive");
        let v5_path = root.join("spin.mpsdom");
        store
            .save_archive_to(&v5_path, &archive)
            .expect("save v5 archive");

        // --- v5: the spin survives, and the archive says nothing was lost ---
        let report = w.domain_restore_from(domain, &v5_path).expect("restore v5");
        assert!(
            !report.angular_velocity_lost,
            "a v5 archive carries the angular-velocity section"
        );
        let got = w.bodies().get(h).unwrap().angvel();
        for (axis, got, want) in [
            ("x", got.x, spin.x),
            ("y", got.y, spin.y),
            ("z", got.z, spin.z),
        ] {
            assert_eq!(
                got.to_bits(),
                want.to_bits(),
                "body angular velocity {axis} must survive archive -> restore bit-for-bit"
            );
        }

        // --- Hand-build a v4 archive: the same bytes with the v5 tail removed ---
        //
        // With no spinning body the tail is exactly `[present = 1][count = 0]`, so
        // dropping the last two bytes and stamping version 4 yields what a v4
        // writer produced: identical body records, no angular-velocity section.
        let mut zeroed = archive.clone();
        for b in &mut zeroed.bodies {
            b.angular_velocity = Vector::ZERO;
        }
        let zero_path = root.join("zero.mpsdom");
        store
            .save_archive_to(&zero_path, &zeroed)
            .expect("save zeroed archive");
        let bytes = std::fs::read(&zero_path).expect("read zeroed archive");
        // v4 = v7 minus the class section (2 bytes: flag + zero count) minus the
        // angular-velocity section (2 bytes, same shape).
        let mut v4 = bytes[..bytes.len() - 4].to_vec();
        v4[4..6].copy_from_slice(&4u16.to_le_bytes());
        let sum = fnv1a64(&v4[15..]);
        v4[7..15].copy_from_slice(&sum.to_le_bytes());
        let v4_path = root.join("old.mpsdom");
        std::fs::write(&v4_path, &v4).expect("write v4 archive");

        // The body still spins from the v5 restore above; a v4 restore must zero
        // it **and say so** — that flag is the only difference the host can see.
        let report = w.domain_restore_from(domain, &v4_path).expect("restore v4");
        assert!(
            report.angular_velocity_lost,
            "a v4 archive has no angular-velocity section; the report must flag it"
        );
        assert_eq!(
            w.bodies().get(h).unwrap().angvel(),
            Vector::ZERO,
            "a v4 archive restores every body with zero angular velocity"
        );

        // Decode level, without a world: the flag and the zero vectors must agree.
        let decoded = decode_archive(&v4).expect("decode hand-built v4 archive");
        assert!(decoded.angular_velocity_lost);
        assert!(
            decoded
                .bodies
                .iter()
                .all(|b| b.angular_velocity == Vector::ZERO),
            "no angular-velocity section means zero for every body"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **Spin must not stop after unload -> load**.
    ///
    /// `domain_unload` freezes the domain's dynamic bodies as `Fixed`, and Rapier's `set_body_type` clears
    /// `vels` **as a whole** -- linear and angular velocity together. `DomainCache` originally stored only
    /// `(position, linear velocity, body type)`, so the angular velocity could never be restored: after one unload->load
    /// every satellite stopped spinning forever, with no numeric error reported (the orbit still matched, it just no longer spun).
    #[test]
    fn unload_load_preserves_angular_velocity() {
        use mps_cosmos::bodies::satellite_builder;

        let root = temp_root("unload_angvel");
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
        let domain = w
            .frames_mut()
            .graph_mut()
            .add_domain(
                universe,
                DomainLattice::default_domain(),
                DomainIndex::new(4, 4, 4),
            )
            .unwrap();
        // A satellite that both orbits and spins: pick an angular velocity that is neither ~0 nor an axial-angle epsilon.
        let mut b = satellite_builder(900.0, Vector::ZERO, Vector::new(0.0, 7450.0, 0.0), 1.5);
        b = b.angvel(Vector::new(0.11, -0.23, 0.37));
        let h = w.insert_body(b);
        w.assign_frame_local(h, domain, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();
        w.domain_register(domain).unwrap();

        let want = w.bodies().get(h).unwrap().angvel();
        assert_ne!(want.x, 0.0, "precondition: the body is spinning");

        w.domain_unload(domain).unwrap();
        w.domain_load(domain).unwrap();

        let got = w.bodies().get(h).unwrap().angvel();
        for (name, a, e) in [
            ("x", got.x, want.x),
            ("y", got.y, want.y),
            ("z", got.z, want.z),
        ] {
            assert_eq!(
                a.to_bits(),
                e.to_bits(),
                "angular velocity {name} must survive unload→load bit-for-bit \
                 (freezing to Fixed zeroes it; the cache must restore it)"
            );
        }
        let _ = std::fs::remove_dir_all(&root);
    }
    /// **A truncated catch-up must be reported** (`truncated` / `sub_dt`).
    ///
    /// `caught_up == true` only says "steps ran", not "it caught up". Falling 33 days behind at a 1 s step needs
    /// 2.8 million steps; truncated to `MAX_CATCH_UP_STEPS`(4096) the `sub_dt` becomes several hundred seconds -- that is one
    /// big-step **coarse pass**, not "caught up". The host decides from that whether to keep catching up or accept the approximation.
    #[test]
    fn catch_up_reports_truncation_and_sub_dt() {
        use mps_cosmos::bodies::satellite_builder;
        use mps_cosmos::domain::{DomainIndex, DomainLattice};
        use mps_cosmos::gravity::CelestialSource;
        use mps_cosmos::offset::{Offset, Position};
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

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
                DomainIndex::new(1, 1, 1),
            )
            .unwrap();
        let star = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                dom,
                Offset::new(1.0e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::StellarSystem,
            )
            .unwrap();
        let mut earth = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        earth.frame = Some(star);
        w.add_celestial(earth);
        let h = w.insert_body(satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(
                0.0,
                get_celestial_body(CelestialBodyId::Earth).gm.sqrt() / 7.0e6f64.sqrt(),
                0.0,
            ),
            1.0,
        ));
        w.assign_frame_local(h, star, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();

        // Short gap: covered at dt, not truncated.
        let short = w.domain_catch_up(dom, 10_000_000).expect("short catch-up");
        assert_eq!(short.steps, 10, "10 s at dt=1 s is 10 steps");
        assert!(!short.truncated, "10 steps is far below the cap");
        assert!(
            (short.sub_dt - 1.0).abs() < 1e-12,
            "sub_dt equals the world dt"
        );
        assert!(short.moved());

        // Long gap (33 days): the step count is capped at MAX_CATCH_UP_STEPS and truncation must be reported.
        let gap_micros = 33 * 24 * 3600 * 1_000_000i64;
        let long = w.domain_catch_up(dom, gap_micros).expect("long catch-up");
        assert_eq!(
            long.steps,
            mps_cosmos::world::MAX_CATCH_UP_STEPS,
            "the step count is capped"
        );
        assert!(
            long.truncated,
            "a gap of 33 days at 1 s steps needs ~2.8M steps; hitting the cap MUST be reported"
        );
        assert!(
            long.sub_dt > 1.0,
            "when truncated the sub_dt grows beyond dt; got {}",
            long.sub_dt
        );
        // 33e6 s / 4096 ~ 8058 s, the magnitude checks out.
        assert!(
            (long.sub_dt - 33.0 * 86400.0 / 4096.0).abs() < 1.0,
            "sub_dt must be gap/steps; got {}",
            long.sub_dt
        );

        // Zero/negative gap: nothing to do, and no truncation reported.
        let none = w.domain_catch_up(dom, 0).expect("zero gap");
        assert_eq!(none.steps, 0);
        assert!(!none.truncated);
        assert_eq!(none.sub_dt, 0.0);
        assert!(!none.moved());
    }
    // ------------------------------------------------ 6. Exact anchors (v6)

    /// A galaxy origin cannot be held exactly by the runtime f64, so the archive carries an
    /// **exact anchor** beside it: the value survives the round trip unchanged while the f64
    /// origin is reported as approximate.
    #[test]
    fn exact_anchor_survives_a_roundtrip_that_f64_cannot() {
        use mps_cosmos::storage::{GalaxyDecimal, StoredCoord};

        let root = temp_root("anchor");
        let store = DomainStore::new(&root);

        // 1e21 m + 123 456.789 m: far below one f64 ulp (2^18 m) at that magnitude.
        let text = "1000000000000000123456.789";
        let exact = GalaxyDecimal::parse_metres(text).expect("valid decimal");
        let mut a = rich_archive();
        let galaxy = a
            .frames
            .iter_mut()
            .find(|f| f.level == Some(FrameLevel::Galaxy))
            .expect("the fixture has a galaxy frame");
        let galaxy_id = galaxy.id;
        galaxy.anchor = Some(StoredCoord::Galaxy([
            exact,
            GalaxyDecimal::from_micros(0),
            GalaxyDecimal::from_micros(0),
        ]));
        let expected = galaxy.anchor.clone().expect("just set");

        let stats = store.save(&a).expect("save");
        let path = root.join(format!("80_3_-2_7.{DOMAIN_ARCHIVE_EXT}"));
        let bytes = std::fs::read(&path).expect("the archive must exist");
        assert_eq!(bytes.len() as u64, stats.bytes as u64);

        let b = store.load(&a.index, a.edge_exp).expect("load");
        let restored = b
            .frames
            .iter()
            .find(|f| f.id == galaxy_id)
            .and_then(|f| f.anchor.clone())
            .expect("the anchor must come back");
        assert_eq!(
            restored, expected,
            "the exact anchor must survive byte for byte"
        );

        // The f64 origin the world will hold is *not* the exact value, and the archive says by
        // how much rather than pretending otherwise.
        assert!(
            b.anchor_rounding_m > 1.0e4,
            "the f64 grid step at 1e21 m must be reported, got {:e}",
            b.anchor_rounding_m
        );

        // Saving the same archive again produces the same bytes: the anchor section is
        // deterministic like every other field.
        store.save(&a).expect("save again");
        let again = std::fs::read(&path).expect("the archive must exist");
        assert_eq!(
            again, bytes,
            "encoding must be deterministic with an anchor"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    /// A v5 archive - which has no anchor flag - is still readable, and reports no rounding.
    #[test]
    fn v5_archives_still_load_without_anchors() {
        let root = temp_root("v5compat");
        let store = DomainStore::new(&root);
        // No spinning body and no class, so both v5-and-later tail sections are exactly
        // `[flag = 1][count = 0]` - two bytes each - and can be cut off precisely.
        let mut a = rich_archive();
        for body in &mut a.bodies {
            body.angular_velocity = Vector::ZERO;
            body.class = None;
        }
        store.save(&a).expect("save");

        let path = root.join(format!("80_3_-2_7.{DOMAIN_ARCHIVE_EXT}"));
        let bytes = std::fs::read(&path).expect("the archive must exist");
        // v5 = v7 minus the class section (2 bytes: flag + zero count). The angular-velocity
        // section stays: that is exactly what distinguishes v5 from v4.
        let mut bytes = bytes[..bytes.len() - 2].to_vec();
        bytes[4..6].copy_from_slice(&5u16.to_le_bytes());
        let sum = fnv1a64(&bytes[15..]);
        bytes[7..15].copy_from_slice(&sum.to_le_bytes());

        let b = mps_cosmos::domain_store::decode_archive(&bytes).expect("v5 must stay readable");
        assert_eq!(b.frames.len(), a.frames.len());
        assert!(b.frames.iter().all(|f| f.anchor.is_none()));
        assert_eq!(b.anchor_rounding_m, 0.0);
        assert!(!b.angular_velocity_lost, "v5 still has the angvel section");
        assert!(b.body_class_lost, "v5 predates the class section");
        assert!(b.bodies.iter().all(|body| body.class.is_none()));

        let _ = std::fs::remove_dir_all(&root);
    }

    /// A v6 archive predates the class section: every class is `None` and the report says the
    /// information is missing rather than "the host never classified anything".
    #[test]
    fn v6_archives_report_lost_body_classes() {
        let root = temp_root("v6compat");
        let store = DomainStore::new(&root);
        let mut a = rich_archive();
        for body in &mut a.bodies {
            body.class = None;
        }
        store.save(&a).expect("save");

        let path = root.join(format!("80_3_-2_7.{DOMAIN_ARCHIVE_EXT}"));
        let bytes = std::fs::read(&path).expect("the archive must exist");
        // v6 = v7 minus the class section only.
        let mut bytes = bytes[..bytes.len() - 2].to_vec();
        bytes[4..6].copy_from_slice(&6u16.to_le_bytes());
        let sum = fnv1a64(&bytes[15..]);
        bytes[7..15].copy_from_slice(&sum.to_le_bytes());

        let b = mps_cosmos::domain_store::decode_archive(&bytes).expect("v6 must stay readable");
        assert!(b.body_class_lost, "a v6 archive cannot carry classes");
        assert!(b.bodies.iter().all(|body| body.class.is_none()));
        assert!(!b.angular_velocity_lost, "v6 still has the angvel section");

        let _ = std::fs::remove_dir_all(&root);
    }
    /// The declared class survives the archive round trip (v7), including the S-type star index.
    #[test]
    fn body_class_survives_the_archive_roundtrip() {
        use mps_cosmos::body_role::BodyClass;
        use mps_cosmos::star_system::PlanetClass;

        let root = temp_root("bodyclass");
        let store = DomainStore::new(&root);
        let mut a = rich_archive();
        let system = FrameId::from_index(2);
        // One of each shape that carries a payload.
        a.bodies[0].class = Some(BodyClass::Planet {
            system,
            class: PlanetClass::SingleStar { star: 1 },
        });
        a.bodies[1].class = Some(BodyClass::Satellite { primary: system });

        store.save(&a).expect("save");
        let b = store.load(&a.index, a.edge_exp).expect("load");
        assert!(!b.body_class_lost, "v7 carries the class section");
        assert_eq!(b.bodies[0].class, a.bodies[0].class);
        assert_eq!(b.bodies[1].class, a.bodies[1].class);

        // Re-saving produces the same bytes: the section is deterministic.
        let path = root.join(format!("80_3_-2_7.{DOMAIN_ARCHIVE_EXT}"));
        let first = std::fs::read(&path).expect("the archive must exist");
        store.save(&a).expect("save again");
        let again = std::fs::read(&path).expect("the archive must exist");
        assert_eq!(again, first);

        let _ = std::fs::remove_dir_all(&root);
    }

    /// "The host never classified anything" and "the archive could not say" are different
    /// answers, and only the second sets the report flag.
    #[test]
    fn unclassified_is_not_the_same_as_lost() {
        let root = temp_root("unclassified");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        assert!(
            a.bodies.iter().all(|body| body.class.is_none()),
            "the fixture declares nothing"
        );
        store.save(&a).expect("save");
        let b = store.load(&a.index, a.edge_exp).expect("load");
        assert!(
            !b.body_class_lost,
            "a v7 archive always carries the section, so nothing was lost"
        );
        assert!(b.bodies.iter().all(|body| body.class.is_none()));

        let _ = std::fs::remove_dir_all(&root);
    }
}
