//! `mps_cosmos::domain_store` 测试 —— 宇宙域文件存档的守门（ §7）。
//!
//! 六组断言：
//!
//! 1. **自包含**：归档带拓扑/层级/名字/星域元数据，**空世界**也能重建整棵子树；
//! 2. **无损**：编码 → 解码 → 逐位相等（f64 用 `to_bits` 比），含 BigInt 大索引与名字；
//! 3. **省空间**：比朴素定宽布局小，且恒等姿态/零原点/零角速度/无名字确实不落字节；
//! 4. **确定性**：同一状态写两次，字节完全相同；
//! 5. **损坏检测**：魔数/版本/校验和/截断/尾部多余字节一律报错，不返回半个世界；
//! 6. **绝对路径**：相对路径一律拒绝，且被拒时**不改变**世界状态。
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

    /// 一个隔离的临时目录（进程 id + 计数器，避免并行测试互踩）。
    ///
    /// 放 workspace 的 `target/` 下而不是 `%TEMP%`：某些受限环境里系统临时目录
    /// 对本进程不可写（会得到 `PermissionDenied`），而 `target/` 一定可写。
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
        }
    }

    /// 一份「有内容」的归档：4 帧（域/星系/星域/恒星）+ 1 个带名字与星域元数据的帧。
    fn rich_archive() -> DomainArchive {
        let mut sector = frame(2, Some(1), FrameLevel::Sector, Some("猎户臂 0 号星域"));
        sector.sector = Some((SectorIndex::new(-3, 7, -1), 53));
        sector.rotation = Rotation::from_xyzw(0.1, 0.2, 0.3, 0.9);
        sector.omega = Vector::new(1.0e-4, -2.0e-4, 3.0e-4);
        DomainArchive {
            frame: FrameId::from_index(0),
            timestamp: 100_000_000,
            index: DomainIndex::new(3, -2, 7),
            edge_exp: 80,
            name: Some("本星系群".to_owned()),
            frames: vec![
                frame(0, None, FrameLevel::Domain, Some("本星系群")),
                frame(1, Some(0), FrameLevel::Galaxy, Some("银河系")),
                sector,
                frame(3, Some(2), FrameLevel::Star, Some("太阳")),
            ],
            bodies: vec![
                ArchivedBody {
                    handle: handle(0, 1),
                    frame: FrameId::from_index(3),
                    position: Position::new(1.0e11, 2.0e11, 3.0e11),
                    velocity: Vector::new(1.0, 2.0, 3.0),
                    body_type: RigidBodyType::Dynamic,
                },
                ArchivedBody {
                    handle: handle(5, 2),
                    frame: FrameId::from_index(2),
                    position: Position::new(-1.0, -2.0, -3.0),
                    velocity: Vector::ZERO,
                    body_type: RigidBodyType::Fixed,
                },
            ],
        }
    }

    // ------------------------------------------------ 2. 无损

    /// 编码 → 解码必须逐位回到同一个归档（f64 用 `to_bits` 比）。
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
        assert_eq!(b.name, a.name, "域名");

        assert_eq!(b.frames.len(), a.frames.len());
        for (x, y) in b.frames.iter().zip(a.frames.iter()) {
            assert_eq!(x.id, y.id);
            assert_eq!(x.parent, y.parent, "父帧（拓扑）");
            assert_eq!(x.level, y.level, "层级");
            assert_eq!(x.name, y.name, "名字");
            assert_eq!(x.sector, y.sector, "星域元数据");
            assert_eq!(x.origin.xyz().0.to_bits(), y.origin.xyz().0.to_bits());
            assert_eq!(x.rotation.x.to_bits(), y.rotation.x.to_bits());
            assert_eq!(x.rotation.w.to_bits(), y.rotation.w.to_bits());
            assert_eq!(x.omega.x.to_bits(), y.omega.x.to_bits());
        }
        assert_eq!(b.bodies.len(), a.bodies.len());
        for (x, y) in b.bodies.iter().zip(a.bodies.iter()) {
            assert_eq!(x.handle, y.handle);
            assert_eq!(x.frame, y.frame, "体挂在哪个帧下");
            assert_eq!(x.body_type, y.body_type);
            assert_eq!(x.position.xyz().0.to_bits(), y.position.xyz().0.to_bits());
            assert_eq!(x.velocity.z.to_bits(), y.velocity.z.to_bits());
        }
        let _ = std::fs::remove_dir_all(&root);
    }

    /// BigInt 索引（远超 i128）也能逐位往返——存档不能把「无限」压回 128 位。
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
        assert_eq!(b.index, index, "2^300 必须原样回来");
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 3. 省空间

    /// 比朴素定宽布局小，且**被省略的字段确实不落字节**。
    ///
    /// 用「把默认值填成真值，体积必须恰好增加已知字节数」来量化：原点 24、姿态 32、
    /// 角速度 24、名字 1+3。这条比「省了百分之几」更硬——它钉住的是**哪几个字段、
    /// 每个多少字节**。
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
            }],
            bodies: vec![],
        };
        let stats = store.save(&bare).expect("save bare");
        assert!(
            stats.bytes < stats.naive_bytes,
            "必须比朴素布局小：{} vs {}",
            stats.bytes,
            stats.naive_bytes
        );
        assert!(
            stats.saved_ratio() > 0.40,
            "至少省 40%：got {:.1}%",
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
            "原点 24 + 姿态 32 + 角速度 24 + 名字长度前缀 1 + 3 字节"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 4. 确定性

    /// 同一状态写两次，字节完全相同（否则归档无法 diff，也无法当测试夹具）。
    #[test]
    fn archive_is_deterministic() {
        let root = temp_root("determinism");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        store.save(&a).expect("save 1");
        let first = std::fs::read(store.archive_path(&a.index, a.edge_exp).unwrap()).unwrap();
        store.save(&a).expect("save 2");
        let second = std::fs::read(store.archive_path(&a.index, a.edge_exp).unwrap()).unwrap();
        assert_eq!(first, second, "两次写入必须逐字节相同");
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 5. 损坏检测

    /// 魔数 / 版本 / 校验和 / 截断 / 多余字节 —— 一律 `InvalidData`。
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
            DOMAIN_ARCHIVE_VERSION, 4,
            "v4 = v2 拓扑/名字 + i64 微秒时间戳"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 6. 路径

    /// 文件名由索引确定性推出、落在根目录内，且 `exists`/`remove` 自洽。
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
        assert!(path.starts_with(&root), "必须落在根目录内");
        assert!(!store.exists(&index, 80), "还没写");
        let a = DomainArchive {
            frame: FrameId::from_index(0),
            timestamp: 0,
            index: index.clone(),
            edge_exp: 80,
            name: None,
            frames: vec![],
            bodies: vec![],
        };
        store.save(&a).expect("save");
        assert!(store.exists(&index, 80));
        assert!(store.remove(&index, 80).unwrap(), "第一次删成功");
        assert!(!store.remove(&index, 80).unwrap(), "第二次已是 NotFound");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **相对路径一律拒绝**：相对路径随进程工作目录漂移。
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

    /// `save_archive_to` / `load_archive_from` 用调用方给的路径（任意文件名/深度）。
    #[test]
    fn save_to_and_load_from_honour_the_given_path() {
        let root = temp_root("explicit");
        let store = DomainStore::new(&root);
        let a = rich_archive();
        let path = root.join("a/b/c/custom-name.bin");
        let stats = store.save_archive_to(&path, &a).expect("save_archive_to");
        assert!(stats.bytes > 0);
        assert!(path.is_file(), "自定义路径必须真的写出来");
        let b = store.load_archive_from(&path).expect("load_archive_from");
        assert_eq!(b.frames.len(), a.frames.len());
        assert_eq!(b.index, a.index);
        assert!(store.remove_at(&path).unwrap(), "remove_at");
        assert!(!path.exists());
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 读不存在的归档 → `NotFound`。
    #[test]
    fn loading_a_missing_archive_is_not_found() {
        let root = temp_root("missing");
        let store = DomainStore::new(&root);
        let err = store
            .load(&DomainIndex::new(1, 2, 3), 80)
            .expect_err("no such archive");
        assert_eq!(err.kind(), std::io::ErrorKind::NotFound);
    }

    // ------------------------------------------------ 1. 自包含：空世界重建

    /// 建一个带分层（域 → 星系 → 星域 → 恒星）与名字的世界。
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
            .set_name(domain, Some("本星系群"));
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
        w.frames_mut().graph_mut().set_name(galaxy, Some("银河系"));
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
            .set_name(sector, Some("猎户臂 0 号星域"));
        let star = w
            .frames_mut()
            .graph_mut()
            .add_child_leveled(
                sector,
                Offset::new(1.0e19, 0.0, 0.0),
                None,
                Vector::ZERO,
                FrameLevel::Star,
            )
            .unwrap();
        w.frames_mut().graph_mut().set_name(star, Some("太阳"));

        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1)
            .angvel(Vector::new(0.11, -0.23, 0.37));
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, star, Position::new(1.0e11, 2.0, 3.0))
            .expect("assign");
        w.domain_register(domain).expect("register");
        (w, domain)
    }

    /// **归档是自包含的**：一个只有域帧的空世界，能凭归档把整棵子树（含名字、
    /// 层级、父帧关系、星域元数据）与体一起重建出来。
    ///
    /// 这是「存档里也包括星系/星域名等分层数据」这一要求的守门。
    #[test]
    fn archive_rebuilds_the_subtree_in_an_empty_world() {
        let root = temp_root("selfcontained");
        let (mut src, domain) = layered_world();
        let archive = src.build_domain_archive(domain).expect("build");
        // 归档里应当有四层：域 / 星系 / 星域 / 恒星。
        assert_eq!(archive.frames.len(), 4, "域子树里 4 帧");
        assert_eq!(archive.name.as_deref(), Some("本星系群"), "域名");
        let names: Vec<_> = archive
            .frames
            .iter()
            .filter_map(|f| f.name.clone())
            .collect();
        assert!(names.contains(&"银河系".to_owned()), "星系名");
        assert!(names.contains(&"猎户臂 0 号星域".to_owned()), "星域名");
        assert!(names.contains(&"太阳".to_owned()), "恒星名");
        assert!(
            archive
                .frames
                .iter()
                .any(|f| f.sector == Some((SectorIndex::new(-3, 7, -1), 53))),
            "星域元数据必须进档"
        );

        let path = root.join("sub.mpsdom");
        src.domain_archive_to(domain, &path).expect("archive");
        assert_eq!(src.domain_is_loaded(domain), Some(false), "归档即卸载");

        // 目标世界：只有同样编号的域帧，**其它帧全都没有**。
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
        assert_eq!(d2, domain, "编号必须一致，否则归档装不进来");
        // 体也要先存在（体不属于帧图，重建不了）。
        let mut b = satellite_builder(500.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 0.1);
        b = b.gravity_scale(0.0);
        let h = dst.insert_body(b);
        dst.domain_register(d2).expect("register");

        dst.domain_restore_from(d2, &path).expect("restore");

        // 帧被补建出来，且名字/层级/父帧/星域元数据全都回来了。
        let g = dst.frames().graph();
        assert_eq!(g.len(), 5, "宇宙 + 域子树 4 帧");
        let galaxy = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.name()) == Some("银河系"))
            .expect("银河系必须被重建");
        assert_eq!(
            g.frame(galaxy).unwrap().level(),
            Some(FrameLevel::Galaxy),
            "层级必须回来"
        );
        assert_eq!(g.frame(galaxy).unwrap().parent(), Some(d2), "父帧必须回来");
        let sector = g
            .ids()
            .find(|id| g.frame(*id).and_then(|f| f.name()) == Some("猎户臂 0 号星域"))
            .expect("星域名必须被重建");
        assert_eq!(
            g.frame(sector).unwrap().sector(),
            Some((SectorIndex::new(-3, 7, -1), 53)),
            "星域格点元数据必须回来"
        );
        // 体已挂到恒星帧、帧内坐标逐位回来。
        let st = dst.frames().state(h).expect("framed").position;
        assert_eq!(st.xyz().0.to_bits(), 1.0e11f64.to_bits());
        assert!(dst.bodies().get(h).unwrap().is_dynamic(), "体型恢复");
        assert_eq!(dst.domain_is_loaded(d2), Some(true));
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 归档的域帧号与请求的帧不一致 → 拒绝（防止把 A 域的档装到 B 域）。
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
        assert!(w.domain_restore(b, &store).is_err(), "帧号不匹配必须拒绝");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 世界级闭环（原地）：归档 → 恢复，状态逐位相同。
    #[test]
    fn world_archive_and_restore_roundtrip_in_place() {
        let root = temp_root("world");
        let store = DomainStore::new(&root);
        let (mut w, domain) = layered_world();
        let h = w.frames().framed_handles()[0];
        for _ in 0..5 {
            w.step(1.0);
        }
        let before_pos = w.frames().state(h).unwrap().position;
        let before_vel = w.frames().state(h).unwrap().velocity;
        let before_angvel = w.bodies().get(h).unwrap().angvel();
        assert_ne!(
            before_angvel,
            Vector::ZERO,
            "precondition: v4 source has spin"
        );

        let stats = w.domain_archive(domain, &store).expect("archive");
        assert!(stats.bytes > 0);
        assert_eq!(w.domain_is_loaded(domain), Some(false));
        assert!(!w.bodies().get(h).unwrap().is_dynamic(), "卸载冻结");

        w.domain_restore(domain, &store).expect("restore");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
        assert_eq!(
            w.frames().state(h).unwrap().position.xyz().0.to_bits(),
            before_pos.xyz().0.to_bits(),
            "帧内坐标逐位恢复"
        );
        assert_eq!(
            w.frames().state(h).unwrap().velocity.y.to_bits(),
            before_vel.y.to_bits()
        );
        assert!(w.bodies().get(h).unwrap().is_dynamic(), "体型恢复");
        assert_eq!(
            w.bodies().get(h).unwrap().angvel(),
            Vector::ZERO,
            "domain archive v4 has no body angular velocity; cold restore uses explicit zero"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 世界级：`domain_archive_to` 用绝对路径；相对路径被拒**且不改变卸载状态**。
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
            "被拒的路径不该把域弄成卸载态"
        );

        let stats = w.domain_archive_to(domain, &path).expect("archive_to");
        assert!(stats.bytes > 0);
        assert!(path.is_file());
        assert_eq!(w.domain_is_loaded(domain), Some(false));

        w.domain_restore_from(domain, &path).expect("restore_from");
        assert_eq!(w.domain_is_loaded(domain), Some(true));
        let _ = std::fs::remove_dir_all(&root);
    }

    // ------------------------------------------------ 7. 宇宙时间戳

    /// 归档写入失败时，域必须仍保持加载态：写入成功后才允许卸载。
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

    /// 时间戳只在**真的推进**时前进：跳过的一步不该消耗时间。
    #[test]
    fn timestamp_advances_only_on_real_steps() {
        use mps_cosmos::world::StepResult;
        let mut w = CosmosWorld::new(CosmosWorldConfig {
            dt: 1.0,
            ..CosmosWorldConfig::default()
        });
        assert_eq!(w.timestamp(), 0, "初始时刻");
        for expect in 1..=3 {
            assert!(matches!(w.step(1.0), StepResult::Stepped(_)));
            assert_eq!(w.timestamp(), expect as i64 * 1_000_000, "每步推进 dt");
        }
        // 跳过的一步不推进时间。
        assert!(matches!(w.step(f64::NAN), StepResult::Skipped(_)));
        assert!(matches!(w.step(0.0), StepResult::Skipped(_)));
        assert!(matches!(w.step(-1.0), StepResult::Skipped(_)));
        assert_eq!(w.timestamp(), 3_000_000, "Skipped 不消耗时间");
        // 拨钟：只改标签。
        w.set_timestamp(1_000_000_000);
        assert_eq!(w.timestamp(), 1_000_000_000, "1e3 s = 1e9 µs");
        assert_eq!(w.time_seconds(), 1000.0);
        // 刻度换算：非有限的 dt 不推进时间，超大 dt 饱和而不是回绕。
        assert_eq!(
            mps_cosmos::world::micros_from_seconds(f64::INFINITY),
            0,
            "非有限 dt"
        );
        assert_eq!(
            mps_cosmos::world::micros_from_seconds(1e300),
            i64::MAX,
            "超大 dt 必须饱和"
        );
        assert_eq!(mps_cosmos::world::micros_from_seconds(0.5), 500_000, "亚秒");
    }

    /// 归档记下归档时刻；读档时报告缺口，并且**不**偷偷补算。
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

        // 世界继续走 10 秒（域已卸载）。
        for _ in 0..10 {
            w.step(1.0);
        }
        assert_eq!(w.timestamp(), 15_000_000);

        let report = w.domain_restore_from(domain, &path).expect("restore");
        assert_eq!(report.archive_micros, 5_000_000, "归档时刻");
        assert_eq!(report.world_micros, 15_000_000, "世界现在");
        assert_eq!(report.gap_micros, 10_000_000, "缺口 10 秒");
        assert!(!report.caught_up, "只读档，不补算");
        assert_eq!(report.catch_up_steps, 0);
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 补算把域推到世界现在：与「一直在线」的参照世界逐位一致。
    ///
    /// 这条钉的是补算的**语义正确性**，不只是「步数非零」：卸载 → 继续走 → 读档 →
    /// 补算之后的位置，必须等于同一个域**从未被卸载**时的位置。
    #[test]
    fn catch_up_matches_an_always_online_world() {
        use mps_cosmos::gravity::CelestialSource;
        use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

        let root = temp_root("catchup");
        let path = root.join("dom.mpsdom");
        let gm = get_celestial_body(CelestialBodyId::Earth).gm;

        // 同一个世界的两份拷贝：一份一直在线，一份中途卸载。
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
                    FrameLevel::Star,
                )
                .unwrap();
            // 天体源只让这个体感受它 → 域外体被冻结不影响结果。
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
        let want = online.frames().state(h_online).unwrap().position;

        let (mut offline, domain, h) = build();
        for _ in 0..5 {
            offline.step(1.0);
        }
        offline.domain_archive_to(domain, &path).expect("archive");
        for _ in 0..15 {
            offline.step(1.0);
        }
        assert_eq!(offline.timestamp(), 20_000_000, "两条时间线对齐到同一时刻");

        let report = offline
            .domain_restore_and_catch_up_from(domain, &path)
            .expect("restore+catch_up");
        assert_eq!(report.archive_micros, 5_000_000);
        assert_eq!(report.world_micros, 20_000_000);
        assert_eq!(report.gap_micros, 15_000_000, "缺口 15 秒");
        assert!(report.caught_up, "应当补算");
        assert_eq!(report.catch_up_steps, 15, "1 s 步长补 15 s 走 15 步");
        assert_eq!(
            offline.timestamp(),
            20_000_000,
            "补算消耗积压，不推进世界时钟"
        );

        let got = offline.frames().state(h).unwrap().position;
        assert_eq!(
            got.xyz().0.to_bits(),
            want.xyz().0.to_bits(),
            "补算后 x 必须与「一直在线」逐位一致：got {:.6e}, want {:.6e}",
            got.xyz().0,
            want.xyz().0
        );
        assert_eq!(got.xyz().1.to_bits(), want.xyz().1.to_bits(), "y");
        assert_eq!(got.xyz().2.to_bits(), want.xyz().2.to_bits(), "z");
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **补算不得把域外的体永久停住**。
    ///
    /// `domain_catch_up` 为了「别顺手推别的域」会把域外动态体临时冻成 `Fixed`。
    /// 而 Rapier 在 `set_body_type(Fixed)` 里直接 `self.vels = zero()`——只还原体型
    /// 的话，域外那些**不带帧**的体会永久失速：它们没有 `FrameScope` 条目，没有
    /// 任何后续路径会重建速度，于是从 0 被引力重新加速，轨道形状全错。
    ///
    /// 这条测试的判据是「速度逐位不变」，而不是「速度不为零」——后者太弱，一个
    /// 被重新加速过的体也非零。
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
                FrameLevel::Star,
            )
            .unwrap();
        let mut earth = CelestialSource::new(get_celestial_body(CelestialBodyId::Earth), 0);
        earth.frame = Some(star);
        w.add_celestial(earth);
        // 域内一个体（补算的 movers）。
        let inside = w.insert_body(satellite_builder(
            1000.0,
            Vector::ZERO,
            Vector::new(0.0, gm.sqrt() / 7.0e6f64.sqrt(), 0.0),
            1.0,
        ));
        w.assign_frame_local(inside, star, Position::new(7.0e6, 0.0, 0.0))
            .unwrap();
        // 域外一个**不带帧**的动态体（关键：它没有 FrameScope 条目）。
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

        // 读档并补算一大段缺口。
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

    /// **对已卸载的域再次归档，存的必须是原体型而不是 `Fixed`**。
    ///
    /// `domain_unload` 会把域内动态体冻成 `Fixed`。而「卸载 → 归档」可以重复调
    /// （`DomainStore` 的用法就是这样：先卸载释放内存，再落盘）。第二次起活体的
    /// 体型都是 `Fixed`，直接读它写档 = 把冻结当成定义 → 恢复后整个域的天体永久
    /// 静止，而且没有任何错误。
    ///
    /// 真值在 `DomainCache`（存的正是卸载**前**的体型）。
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

        // 第一次：卸载前归档（体型正确）。
        w.domain_unload(domain).unwrap();
        let first = w.build_domain_archive(domain).expect("archive #1");
        assert_eq!(
            first.bodies[0].body_type,
            RigidBodyType::Dynamic,
            "the first archive must record the real type"
        );

        // 第二次：域**已经**是卸载态（活体 `Fixed`），再归档一次。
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

    /// **卸载 → 加载之后自转不能停**。
    ///
    /// `domain_unload` 把域内动态体冻成 `Fixed`，而 Rapier 的 `set_body_type` 会把
    /// `vels` **整体**清零——线速度与角速度一起。`DomainCache` 早期只存了
    /// `(位置, 线速度, 体型)`，于是角速度永远补不回来：一次 unload→load 之后
    /// 所有卫星永久停止自转，而没有任何数值会报错（轨道还对着，只是不再转）。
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
        // 一个既公转又自转的卫星：角速度取一个不像 0、也不像轴角小量的值。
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
    /// **补算被截断时必须上报**（`truncated` / `sub_dt`）。
    ///
    /// `caught_up == true` 只说「跑了步」，不说「追平了」。落后 33 天在 1 s 步长下要
    /// 280 万步，被截到 `MAX_CATCH_UP_STEPS`(4096) 后 `sub_dt` 会变成几百秒——那是一次
    /// 大步长的**粗算**，不是「追上了」。宿主据此决定继续补还是接受近似。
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
                FrameLevel::Star,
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

        // 短缺口：按 dt 走完，不截断。
        let short = w.domain_catch_up(dom, 10_000_000).expect("short catch-up");
        assert_eq!(short.steps, 10, "10 s at dt=1 s is 10 steps");
        assert!(!short.truncated, "10 steps is far below the cap");
        assert!(
            (short.sub_dt - 1.0).abs() < 1e-12,
            "sub_dt equals the world dt"
        );
        assert!(short.moved());

        // 长缺口（33 天）：步数被截到 MAX_CATCH_UP_STEPS，必须报 truncated。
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
        // 33e6 s / 4096 ≈ 8058 s，量级对得上。
        assert!(
            (long.sub_dt - 33.0 * 86400.0 / 4096.0).abs() < 1.0,
            "sub_dt must be gap/steps; got {}",
            long.sub_dt
        );

        // 零/负缺口：什么都不做，也不报截断。
        let none = w.domain_catch_up(dom, 0).expect("zero gap");
        assert_eq!(none.steps, 0);
        assert!(!none.truncated);
        assert_eq!(none.sub_dt, 0.0);
        assert!(!none.moved());
    }
}
