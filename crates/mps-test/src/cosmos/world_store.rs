//! `mps_cosmos::world_store` 测试 —— 世界级快照的守门。
//!
//! 六组断言：
//!
//! 1. **冷启动**：存盘 → 全新世界读回 → 继续 step，与「原世界一直跑」逐位一致；
//! 2. **体定义完整**：质量/主惯量/体型/阻尼/`gravity_scale` 都回来（不只是坐标）；
//! 3. **引力源完整**：n-body 的不规则质点与近场参数、天体源的 J 带谐系数都不丢；
//! 4. **配置完整**：积分器/步长/软化/重力锚（错了会从第一步就分叉）；
//! 5. **确定性**：同一状态写两次，字节相同；
//! 6. **损坏检测**：魔数/版本/校验和/截断/尾部多余字节一律报错。
//!
//! 第 2、3 组是本模块存在的理由：`domain_store` 只存状态，不存定义，所以那份档
//! 离开本进程就读不回来。

#![cfg(test)]

mod tests {
    use mps_cosmos::bodies::satellite_builder;
    use mps_cosmos::domain::{DomainIndex, DomainLattice};
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::gravity::{CelestialSource, MassPoint};
    use mps_cosmos::offset::{Offset, Position};
    use mps_cosmos::sector::{SectorIndex, SectorLattice};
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

    /// 一个「什么都有」的世界：4 层帧 + 星域 + 宇宙域 + 名字 + 带帧体 + 不规则 n-body
    /// + 天体源。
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
                SectorLattice::new(53).unwrap(),
                SectorIndex::new(-17, 42, -3),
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

        // 一个带帧体。
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::new(0.0, 7000.0, 0.0), 2.5);
        b = b.gravity_scale(0.0);
        let h = w.insert_body(b);
        w.assign_frame_local(h, star, Position::new(7.0e6, 1.0, -2.0))
            .expect("assign");

        // 一个不规则 n-body 源（带质点 + 近场参数）——只存质量会静默降级成单质点。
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

        // 一个天体源。
        let mut cel = CelestialSource::new(
            get_celestial_body(CelestialBodyId::Earth),
            get_celestial_body(CelestialBodyId::Earth).max_degree,
        );
        cel.position = Vector::new(1.0e11, 0.0, 0.0);
        w.add_celestial(cel);

        w
    }

    /// **冷启动**：存盘 → 全新世界读回 → 继续跑，与「原世界一直跑」逐位一致。
    ///
    /// 这是本模块存在的理由。`domain_store` 那份档做不到这一步（它不存体定义）。
    #[test]
    fn cold_start_matches_an_uninterrupted_world() {
        let root = temp_root("cold");
        let store = WorldStore::new(&root);

        // 原世界：先跑 5 步，存盘，再跑 5 步。
        let mut original = rich_world();
        for _ in 0..5 {
            original.step(1.0);
        }
        let archive = original.build_world_archive();
        store.save("world", &archive).expect("save");
        for _ in 0..5 {
            original.step(1.0);
        }

        // 全新世界：读档 → 再跑 5 步。
        let loaded = store.load("world").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");
        for _ in 0..5 {
            restored.step(1.0);
        }

        assert_eq!(original.timestamp(), restored.timestamp(), "时间戳对齐");
        assert_eq!(
            original.frames().graph().len(),
            restored.frames().graph().len(),
            "帧数一致"
        );

        // 逐体逐位比较：位置、速度、质量属性。
        let mut compared = 0;
        for (h, a) in original.bodies().iter() {
            let Some(b) = restored.bodies().get(h) else {
                panic!("body {h:?} missing after cold start");
            };
            let sa = original
                .frames()
                .state(h)
                .map(|s| (s.position.to_vector(), s.velocity))
                .unwrap_or((a.translation(), a.linvel()));
            let sb = restored
                .frames()
                .state(h)
                .map(|s| (s.position.to_vector(), s.velocity))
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

    /// **体定义**必须回来：质量、主惯量、体型、阻尼、`gravity_scale`。
    ///
    /// 只比坐标会漏掉这些——而它们是「体还是一样重吗」的唯一依据。
    #[test]
    fn body_definitions_survive_the_roundtrip() {
        let root = temp_root("defs");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("w", &w.build_world_archive()).expect("save");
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

    /// **引力源**必须完整回来：n-body 的质点/近场参数、天体源的 J 带谐系数。
    ///
    /// 只存 `gm` 会让不规则源退化成单质点——引力变了但不报错。这条就是防它。
    #[test]
    fn gravity_sources_survive_the_roundtrip() {
        let root = temp_root("gravity");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("w", &w.build_world_archive()).expect("save");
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

    /// **配置**必须回来：积分器 / 步长 / 软化。
    ///
    /// 积分器错了会以错误的阶数前进——每一步都偏，而且没有任何数值会报错。
    #[test]
    fn config_survives_the_roundtrip() {
        let root = temp_root("config");
        let store = WorldStore::new(&root);
        // 世界必须**用**这些配置造出来，否则断言的是「本地变量里的值」而不是世界
        // 的真实配置（本测试第一版就犯了那个错：断言 1e12 而世界是 0）。
        let mut cfg = config();
        cfg.orbit_integration = OrbitIntegration::Yoshida4;
        cfg.n_body_softening_sq = 1.0e12;
        cfg.verlet_substeps = 3;
        cfg.central_body = Some(mps_formula::celestial_data::get_celestial_body(
            CelestialBodyId::Sun,
        ));
        let mut w = CosmosWorld::new(cfg);
        // `sun_position` 没有 config 入口（它随场景变），走 setter。
        w.set_sun_position(Vector::new(1.5e11, 0.0, 0.0));
        w.set_timestamp(1_234_567);
        let archive = w.build_world_archive();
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
        // 物理环境（v4）：这几项都会改变力律，缺一个就从第一步开始偏。
        assert_eq!(loaded.sun_position.x, 1.5e11, "sun position archived");
        assert_eq!(loaded.central_body, Some(0), "central body = Sun (id 0)");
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

    /// 同一状态写两次，字节完全相同。
    #[test]
    fn archive_is_deterministic() {
        let root = temp_root("determinism");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("a", &w.build_world_archive()).expect("save 1");
        let first = std::fs::read(root.join("a.mpsworld")).unwrap();
        store.save("a", &w.build_world_archive()).expect("save 2");
        let second = std::fs::read(root.join("a.mpsworld")).unwrap();
        assert_eq!(
            first, second,
            "two writes of the same state must be identical"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 损坏的档案一律报错，不返回半个世界。
    #[test]
    fn corrupt_archives_are_rejected() {
        let root = temp_root("corrupt");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("a", &w.build_world_archive()).expect("save");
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
            WORLD_ARCHIVE_VERSION, 5,
            "v2 arena, v3 orientation, v4 physics environment, v5 named non-solar celestials"
        );
        assert_eq!(
            WORLD_ARCHIVE_MIN_VERSION, 1,
            "v1 archives must stay readable"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// **v1 档必须仍能读**（前向兼容：新字段可缺省）。
    ///
    /// 迁移策略是「新字段一律可缺省」，所以 `decode_world` 接受
    /// `MIN_VERSION..=VERSION` 而不是只认最新值。这条测试把当前档**逐段削回 v1**
    /// （去掉 arena 段与物理环境段），断言它解码成功、`arena == None`、物理配置
    /// 全部取默认值。
    ///
    /// 反方向不成立也不该成立：旧程序读新档必须拒绝，因为缺字段补不出来。
    #[test]
    fn v1_archives_stay_readable() {
        let root = temp_root("v1");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let archive = w.build_world_archive();
        store.save("w", &archive).expect("save");
        let current = std::fs::read(root.join("w.mpsworld")).unwrap();

        // 按「尾部段」逐段削回 v1，削的顺序与写入顺序相反。
        // 布局：magic(4) version(2) reserved(1) checksum(8) body...
        let mut body = current[15..].to_vec();

        // 1) arena 段（v2）：rich_world 没开 arena → 一个 0 字节。
        assert_eq!(
            *body.last().unwrap(),
            0,
            "rich_world has no arena, so the trailing arena flag is a single 0"
        );
        body.pop();

        // 2) 物理环境段（v4）：3×f64 太阳位置 + varint 中心天体 + u8 自适应标志
        //    + f64 容差 + u8 相对论序号。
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

        // 反过来：比当前版本更新的档必须拒绝（缺字段补不出来）。
        let mut future = current.clone();
        future[4] = 0xFF;
        future[5] = 0x00;
        assert!(
            decode_world(&future).is_err(),
            "a future version must be rejected, not guessed"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// arena **容量**随快照往返；内容不存（那是宿主映射的输出通道）。
    #[test]
    fn arena_capacity_survives_but_not_its_contents() {
        let root = temp_root("arena");
        let store = WorldStore::new(&root);

        let mut w = CosmosWorld::new(config());
        assert!(w.create_shared_arena(128, 32), "create arena");
        let archive = w.build_world_archive();
        assert_eq!(archive.arena, Some((128, 32)), "capacity is archived");

        store.save("w", &archive).expect("save");
        let mut restored = CosmosWorld::new(config());
        restored
            .restore_world(&store.load("w").expect("load"))
            .expect("restore");

        let again = restored.build_world_archive();
        assert_eq!(
            again.arena,
            Some((128, 32)),
            "the rebuilt arena keeps the same capacity"
        );

        // 没有 arena 的世界：恢复后也不该凭空多出一块。
        let plain = CosmosWorld::new(config());
        store
            .save("plain", &plain.build_world_archive())
            .expect("save");
        let mut norest = CosmosWorld::new(config());
        norest
            .restore_world(&store.load("plain").expect("load"))
            .expect("restore");
        assert_eq!(
            norest.build_world_archive().arena,
            None,
            "no arena invented"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 路径约束：名字不能穿越目录；相对路径被拒。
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
        let archive = w.build_world_archive();
        assert!(
            store
                .save_archive_to(std::path::Path::new("relative.mpsworld"), &archive)
                .is_err(),
            "relative paths must be rejected (they drift with the process CWD)"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 帧的**身份**（名字/层级/星域/宇宙域）在快照里也要回来。
    #[test]
    fn frame_identity_survives_the_roundtrip() {
        let root = temp_root("frames");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("w", &w.build_world_archive()).expect("save");
        let loaded = store.load("w").expect("load");
        let mut restored = CosmosWorld::new(config());
        restored.restore_world(&loaded).expect("restore");

        let g = restored.frames().graph();
        let names: Vec<&str> = g.ids().filter_map(|id| g.frame(id)?.name()).collect();
        assert!(names.contains(&"银河系"), "galaxy name");
        assert!(names.contains(&"猎户臂 0 号星域"), "sector name");
        assert!(names.contains(&"太阳"), "star name");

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

    /// **非法元数据必须让整次恢复失败**，不能静默丢身份。
    ///
    /// `set_sector` / `set_domain` 会拒绝 `edge_exp > 1023` 之类的值并返回 `false`。
    /// 第一版 `restore_world` 丢掉了那个返回值：篡改 `edge_exp = 5000` 的快照能
    /// **成功**恢复，只是 `Frame::sector()` 悄悄变成 `None`。世界看起来正常、动力学
    /// 也正常，只有「按区块加载/卸载」失灵——没有数值会报错。这条守门钉住它。
    #[test]
    fn invalid_frame_metadata_must_fail_the_restore() {
        use mps_cosmos::world_store::WorldStoreError;

        let mut w = rich_world();
        let mut archive = w.build_world_archive();
        let sector_edge = archive
            .frames
            .iter_mut()
            .find_map(|f| f.sector.as_mut())
            .expect("rich_world has a sector frame");
        sector_edge.1 = 5000; // > 1023：set_sector 一定拒绝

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

    /// 非法的 `edge_exp` / 不可表示的星域索引在**解码期**就被拒绝。
    ///
    /// 与上一条的分工：上一条钉「恢复期不静默丢」，这条钉「文件坏了能定位到段」。
    /// 两层都要有——解码期报错说的是「文件坏在第几段」，恢复期报错说的是「档案与
    /// 世界模型不合」，宿主对这两件事的反应不同（重新导出 vs 升级程序）。
    #[test]
    fn invalid_metadata_is_rejected_at_decode_time() {
        let root = temp_root("decode_bounds");
        let store = WorldStore::new(&root);
        let w = rich_world();
        let archive = w.build_world_archive();
        store.save("w", &archive).expect("save");
        let good = std::fs::read(root.join("w.mpsworld")).unwrap();
        assert!(
            decode_world(&good).is_ok(),
            "the untampered archive decodes"
        );

        // 直接改字节是脆的（要算校验和）；这里用「改字段 → 重编码 → 解码」的路子，
        // 通过公开的 save 走一遍真实编码。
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

        // 星域索引超出精确半径（`2^52`）：同样在解码期拒绝。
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

    /// **卸载态的域必须原样恢复**：注册表状态 + 体内型 + 冻结。
    ///
    /// 这是本模块第一版真犯过的错：`domain_unload` 把域内动态体冻成 `Fixed`，
    /// 而快照直接读活体的 `body_type`，于是把「冻结」当成定义存了下来。冷启动后
    /// 注册表又是空的，没有任何人解冻——**那些体永久静止，且不报错**。
    ///
    /// 这条同时钉三件事：
    /// 1. 快照里的体型是卸载**前**的真值（不是 `Fixed`）；
    /// 2. 恢复后注册表里有这个域，且处于卸载态；
    /// 3. `domain_load` 之后体恢复成原来的动态体型，能继续动。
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
        // 前置：活体确实被冻结了（否则这条测试测不到真东西）。
        assert_eq!(
            w.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Fixed,
            "precondition: unload freezes dynamic bodies"
        );

        let archive = w.build_world_archive();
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

        // 加载之后必须能继续动——这才是「没丢定义」的真正证据。
        restored.domain_load(dom).expect("load");
        assert_eq!(
            restored.bodies().get(h).unwrap().body_type(),
            RigidBodyType::Dynamic,
            "domain_load must restore the original dynamic type"
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    /// 帧号/句柄对不上时**拒绝**，而不是产生一个混合体。
    #[test]
    fn mismatched_ids_are_rejected() {
        use mps_cosmos::world_store::{WorldArchive, WorldStoreError};

        let mut w = CosmosWorld::new(config());
        let mut archive = w.build_world_archive();
        // 伪造一个不符的体记录：重建出的句柄必然对不上。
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
        });
        let err = w.restore_world(&archive).unwrap_err();
        assert!(
            matches!(err, WorldStoreError::HandleMismatch { .. }),
            "a forged handle must be rejected, got {err:?}"
        );

        // 未知积分器序号。
        let mut archive: WorldArchive = CosmosWorld::new(config()).build_world_archive();
        archive.integrator = 200;
        let err = w.restore_world(&archive).unwrap_err();
        assert!(matches!(err, WorldStoreError::UnknownIntegrator(200)));
        let _ = &mut w;
    }

    /// **姿态必须逐位往返**，而且必须是**四元数**姿态而不是轴角。
    ///
    /// 这条守两个坑：
    /// 1. 第一版 `ArchivedBody` **根本没有 rotation 字段**，恢复出来的体一律「正立」。
    ///    惯量是各向异性的，J2 力矩 / 光压面积 / 指向都从错误姿态起算，静默偏。
    /// 2. `RigidBodyBuilder::rotation()` 收的是**轴角向量**（`AngVector`），不是
    ///    四元数。把四元数喂给它**不会报错**，只会得到一个完全不同的朝向。
    ///    必须用 `pose(Pose::from_parts(_, quat))`。
    ///
    /// 判据用「打乱后的四元数」而不是小角度：小角度下 `rotation(q)` 和 `pose(q)`
    /// 的结果碰巧接近，测不出混淆。
    #[test]
    fn body_orientation_survives_and_is_not_axis_angle_confused() {
        use rapier3d::prelude::Rotation;

        let root = temp_root("rotation");
        let store = WorldStore::new(&root);

        // 一个「明显不是恒等、也不是小轴角」的姿态：绕任意轴转 137°。
        let axis = Vector::new(0.3, -0.5, 0.81).normalize();
        let q = Rotation::from_axis_angle(axis, 137.0_f64.to_radians());

        let mut w = CosmosWorld::new(config());
        let mut b = satellite_builder(1000.0, Vector::ZERO, Vector::ZERO, 2.0);
        b = b.pose(rapier3d::prelude::Pose::from_parts(Vector::ZERO, q));
        let h = w.insert_body(b);

        let archive = w.build_world_archive();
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
    /// **档案里的 NaN / Inf 必须在解码期拒绝**。
    ///
    /// 早期解码直接 `f64::from_le_bytes` 照抄。NaN 质量会让 `MassProperties` 变成
    /// NaN、NaN 位置直接进物理。带帧体的 NaN 会被 `FrameScope` 拦下，但**不带帧**
    /// 的体走 `set_translation`，一路无阻——世界从此全是 NaN，而没有任何错误。
    #[test]
    fn non_finite_values_are_rejected_while_decoding() {
        let root = temp_root("nonfinite");
        let store = WorldStore::new(&root);
        let w = rich_world();
        store.save("w", &w.build_world_archive()).expect("save");
        let good = std::fs::read(root.join("w.mpsworld")).unwrap();
        assert!(
            decode_world(&good).is_ok(),
            "the untampered archive decodes"
        );

        // 用「改字段 → 重编码 → 解码」的路子，走真实编码而不是手改字节。
        for (name, mutate) in [("mass", 0usize), ("dt", 1), ("gravity", 2)] {
            let mut bad = w.build_world_archive();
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

    /// **带恒星 / 系外行星引力源的世界必须能存能读**（v5）。
    ///
    /// 这是「把银河系存档」的实质验收。修之前：`CelestialBodyId` 只有 10 个太阳系
    /// 天体，别的源在归档里写成 `CELESTIAL_ID_UNKNOWN(255)`，还原时直接
    /// `UnknownCelestial(255)` 失败——也就是说**带恒星的世界根本存不下来**。
    ///
    /// v5 的做法是给非太阳系天体写「类别 + 名字」，还原时按名字回表。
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

        let archive = w.build_world_archive();
        // 身份表达正确：30 颗恒星 + 11 颗行星都带类别与名字。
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

        // 每个源都回来了，且 GM 与名字完全一致。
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

    /// 归档里的**名字**在当前表里找不到时必须报错，不能静默换成别的天体。
    ///
    /// 静默替换的后果是「升级后同一份存档的动力学悄悄变了」——比读档失败难查得多。
    #[test]
    fn unknown_stellar_name_is_rejected_not_silently_substituted() {
        use mps_cosmos::galaxy::{build_nearby_stars, register_stellar_gravity};
        use mps_cosmos::world_store::{CelestialBodyKind, WorldStoreError};

        let mut w = CosmosWorld::new(CosmosWorldConfig::default());
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        register_stellar_gravity(&mut w, &stars);
        let mut archive = w.build_world_archive();

        // 把第一个恒星源改名成一个不存在的天体。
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

    /// **无名天体**（宿主自己构造、两张静态表里都没有的体）必须在解码期被拒绝。
    ///
    /// 编码侧对 `body_id == CELESTIAL_ID_UNKNOWN` 且没有名字的情形写一个非法类别
    /// `0xFF`。走真实的 encode → decode 路径（不手改字节，那会先撞上校验和，
    /// 测出来的就不是这件事了）。
    #[test]
    fn unnamed_celestial_is_rejected_at_decode_time() {
        use mps_cosmos::world_store::{ArchivedCelestial, CELESTIAL_ID_UNKNOWN, CelestialBodyKind};

        // 类别编码的边界：合法只有 0 与 1。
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
        let mut archive = w.build_world_archive();
        // 手动塞一个「有 id 哨兵但没有名字」的源。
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
        // 写出来是「忠实的 dump」（格式合法），但内容表达不了身份。
        store.save("unnamed", &archive).expect("save");
        let err = match store.load("unnamed") {
            Ok(_) => panic!("an unnamed non-solar celestial must not decode"),
            Err(e) => e,
        };
        assert_eq!(
            err.kind(),
            std::io::ErrorKind::InvalidData,
            "expected InvalidData, got {err:?}"
        );
        let _ = std::fs::remove_dir_all(&root);
    }
}
