//! `mps_cosmos::galaxy` 测试 —— 用星表建其他恒星系帧树的守门。
//!
//! 五组断言：
//!
//! 1. **星域去重**：同一星域的多颗恒星共用**一个** `Sector` 帧（不是每颗一个）；
//! 2. **层级正确**：`Galaxy → Sector → Star`，且恒星是星域的**兄弟**而非孙子；
//! 3. **帧内偏移是小量**：恒星原点是「星域内偏移」，不是绝对坐标；
//! 4. **复用银河系**：传入已有的银河系帧时不新建第二个；
//! 5. **不建行星**：星表里 `known_planets` 只是数字，帧树里没有 `Planet` 子帧。

mod tests {
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::galaxy::{StellarFrames, build_nearby_stars};
    use mps_cosmos::solar_system::build_solar_system;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::galaxy_data::{NEARBY_STARS, distinct_sectors, star_by_name};
    use rapier3d::prelude::Vector;

    fn world() -> CosmosWorld {
        CosmosWorld::new(CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt: 1.0,
            solver_iterations: 4,
            ccd_substeps: 0,
            n_body_softening_sq: 0.0,
            orbit_integration: OrbitIntegration::Verlet,
            verlet_substeps: 1,
            ..CosmosWorldConfig::default()
        })
    }

    #[test]
    fn builds_one_sector_per_distinct_index() {
        let mut w = world();
        let f: StellarFrames = build_nearby_stars(&mut w, None).expect("build");

        let expected = distinct_sectors();
        assert_eq!(
            f.sectors.len(),
            expected.len(),
            "one Sector frame per distinct index, not one per star"
        );
        // 每条星域都必须是索引 → 帧的映射，且键集合与 `distinct_sectors` 一致。
        for idx in &expected {
            assert!(f.sectors.contains_key(idx), "sector {idx:?} missing");
        }

        // 恒星总数 == 星表长度（每颗都建了）。
        assert_eq!(f.stars.len(), NEARBY_STARS.len());
        // 恒星帧两两不同（没有把多颗恒星塞进同一帧）。
        let mut ids: Vec<_> = f.stars.iter().map(|(_, id)| id.index()).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), f.stars.len(), "every star has its own frame");
    }

    #[test]
    fn hierarchy_is_galaxy_sector_star() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();

        assert_eq!(g.frame(f.galaxy).unwrap().level(), Some(FrameLevel::Galaxy));
        for sector in f.sectors.values() {
            assert_eq!(g.frame(*sector).unwrap().level(), Some(FrameLevel::Sector));
            assert_eq!(
                g.frame(*sector).unwrap().parent(),
                Some(f.galaxy),
                "sectors hang off the galaxy"
            );
        }
        for (name, star) in &f.stars {
            assert_eq!(
                g.frame(*star).unwrap().level(),
                Some(FrameLevel::Star),
                "{name}"
            );
            let parent = g.frame(*star).unwrap().parent().expect("parent");
            assert_eq!(
                g.frame(parent).unwrap().level(),
                Some(FrameLevel::Sector),
                "{name} must hang off a Sector, not off the Galaxy directly"
            );
            // 恒星名写上了。
            assert_eq!(g.frame(*star).unwrap().name(), Some(*name));
        }
    }

    /// 同一星域的两颗恒星必须是**兄弟**（同一个 parent）。
    #[test]
    fn stars_in_the_same_sector_are_siblings() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();

        // 比邻星与半人马座 α A 都在 `(3,-4,-1)`（`galaxy_data` 的实测结果）。
        let proxima = f.star("Proxima Centauri").expect("Proxima");
        let alpha = f.star("Alpha Centauri A").expect("Alpha Cen A");
        assert_eq!(
            g.frame(proxima).unwrap().parent(),
            g.frame(alpha).unwrap().parent(),
            "the two nearest systems share sector (3,-4,-1)"
        );
        // 但它们不是同一帧。
        assert_ne!(proxima, alpha);

        // 反面：Vega 与 Proxima 相距很远，星域必然不同。
        let vega = f.star("Vega").expect("Vega");
        assert_ne!(
            g.frame(vega).unwrap().parent(),
            g.frame(proxima).unwrap().parent(),
            "Vega (25 ly) and Proxima (4.2 ly) are in different sectors"
        );
    }

    /// 帧内偏移必须是**小量**（< 一个星域边长），不是绝对银道坐标。
    ///
    /// 这条钉住分层设计的核心：帧内坐标要小（`f64` 精度），帧间偏移承载大数。
    /// 如果实现里误用了 `galactic_xyz_meters()` 当偏移，偏移会是 1e17 m 量级。
    #[test]
    fn star_origins_are_intra_sector_offsets() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        let edge = f64::from_bits((1023 + 53u64) << 52); // 2^53 m ≈ 0.95 ly

        for (name, star) in &f.stars {
            let (x, y, z) = g.frame(*star).unwrap().origin().xyz();
            let m = x.abs().max(y.abs()).max(z.abs());
            assert!(
                m < edge,
                "{name}: intra-sector offset {m:.4e} m must be < one sector ({edge:.4e} m). \
                 Using the absolute galactic position here would blow this up by orders of magnitude."
            );
            // 也不该是负数（`offset_within_sector` 是非负余量）。
            assert!(
                x >= 0.0 && y >= 0.0 && z >= 0.0,
                "{name}: offsets are remainders"
            );
        }
    }

    /// 传入已有的银河系帧 → 复用它，不新建第二个。
    #[test]
    fn reuses_an_existing_galaxy_frame() {
        let mut w = world();
        // 先建太阳系（它自带一条 Universe → Domain → Galaxy → Sector → Star）。
        let solar = build_solar_system(&mut w, 0.0).expect("solar");
        let before = w.frames().graph().len();

        let f = build_nearby_stars(&mut w, Some(solar.galaxy)).expect("build");

        assert_eq!(
            f.galaxy, solar.galaxy,
            "the caller's galaxy frame must be reused"
        );
        let g = w.frames().graph();
        // 银河系的子帧 = 太阳系星域 + 星表的各星域。
        let child_sectors = g
            .ids()
            .filter(|id| g.frame(*id).and_then(|x| x.parent()) == Some(solar.galaxy))
            .filter(|id| g.frame(*id).and_then(|x| x.level()) == Some(FrameLevel::Sector))
            .count();
        assert_eq!(
            child_sectors,
            1 + f.sectors.len(),
            "the solar sector plus every catalogued sector"
        );
        // 帧数确实是增加了（而不是把旧的清掉）。
        assert!(w.frames().graph().len() > before);
        // 太阳系自己的太阳帧还在。
        assert_eq!(
            g.frame(solar.sun).unwrap().name(),
            Some("Sun"),
            "the existing solar system must be untouched"
        );
    }

    /// 不建 `Planet` 帧：星表只有 `known_planets` 计数，没有轨道根数。
    ///
    /// 这条是**有意的负断言**：将来若有人「顺手」按 `known_planets` 生成一堆行星，
    /// 那些行星的轨道会是编的——不如没有。
    #[test]
    fn no_planet_frames_are_invented() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        let planets = g
            .ids()
            .filter(|id| g.frame(*id).and_then(|x| x.level()) == Some(FrameLevel::Planet))
            .count();
        assert_eq!(
            planets, 0,
            "the star catalogue has no orbital elements, so no Planet frames may appear"
        );

        // 但星表里确实有带行星的恒星（否则这条测试是空的）。
        assert!(
            NEARBY_STARS.iter().any(|s| s.known_planets > 0),
            "sanity: some catalogued stars are known to host planets"
        );
        let _ = f;
    }

    /// 名字查询 + 未知名字。
    #[test]
    fn name_lookup() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        assert!(f.star("sirius").is_some(), "case-insensitive");
        assert!(f.star("Betelgeuse").is_none());
        // 每个名字都能查回自己的帧。
        for (name, id) in &f.stars {
            assert_eq!(f.star(name), Some(*id), "{name}");
        }
    }

    /// 星域帧的名字是**索引描述**（一域多星，不能用恒星名）。
    #[test]
    fn sector_names_describe_the_index_not_a_star() {
        let mut w = world();
        let f = build_nearby_stars(&mut w, None).expect("build");
        let g = w.frames().graph();
        for (idx, sector) in &f.sectors {
            let name = g.frame(*sector).unwrap().name().expect("sector name");
            assert!(
                name.contains("星域"),
                "sector name must describe the region; got {name:?}"
            );
            assert!(
                name.contains(&idx.0.to_string()),
                "sector name must include the index; got {name:?} for {idx:?}"
            );
            // 不能是某颗恒星的名字（同一星域有多颗恒星）。
            assert!(
                star_by_name(name).is_none(),
                "a sector must not be named after a star; got {name:?}"
            );
        }
    }
}
