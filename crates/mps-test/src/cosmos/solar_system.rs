//! `mps_cosmos::solar_system` 测试 —— 用预置星历搭太阳系的守门。
//!
//! 五组断言：
//!
//! 1. **层级正确**：Universe → Domain → Galaxy → Sector → Star → Planet，每级 rank 对；
//! 2. **原点取自星历**：行星帧的偏移等于 J2000 日心位置（不是 0，也不是"摆一圈"）；
//! 3. **倾角进了姿态**：地球 23.4°、天王星 97.8° 都能从帧的姿态反算出来；
//! 4. **角速度进了 ω**：符号与恒星自转周期一致（金星/天王星为负）；
//! 5. **时间可推进**：`days` 变了，行星原点跟着变，且与独立算的轨道一致。

mod tests {
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::solar_system::{SolarSystemFrames, build_solar_system, heliocentric_position};
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::celestial_data::CelestialBodyId;
    use mps_formula::ephemeris::{AU_METERS, solar_system_body};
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

    /// 从帧的姿态四元数反算倾角（度）。绕 x 轴的旋转里 `y=z=0`。
    fn obliquity_from(w: &CosmosWorld, frame: mps_cosmos::frames::FrameId) -> f64 {
        let q = w.frames().graph().frame(frame).unwrap().rotation();
        // q = (sin(θ/2), 0, 0, cos(θ/2))
        2.0 * q.x.atan2(q.w).to_degrees()
    }

    #[test]
    fn build_creates_the_full_hierarchy_with_levels() {
        let mut w = world();
        let f: SolarSystemFrames = build_solar_system(&mut w, 0.0).expect("build");

        let g = w.frames().graph();
        assert_eq!(
            g.frame(f.universe).unwrap().level(),
            Some(FrameLevel::Universe)
        );
        assert_eq!(g.frame(f.domain).unwrap().level(), Some(FrameLevel::Domain));
        assert_eq!(g.frame(f.galaxy).unwrap().level(), Some(FrameLevel::Galaxy));
        assert_eq!(g.frame(f.sector).unwrap().level(), Some(FrameLevel::Sector));
        assert_eq!(g.frame(f.sun).unwrap().level(), Some(FrameLevel::Star));
        assert_eq!(f.planets.len(), 8, "8 planets, the Sun is not a planet");

        // 拓扑：每一级的 parent 必须是上一级。
        assert_eq!(g.frame(f.domain).unwrap().parent(), Some(f.universe));
        assert_eq!(g.frame(f.galaxy).unwrap().parent(), Some(f.domain));
        assert_eq!(g.frame(f.sector).unwrap().parent(), Some(f.galaxy));
        assert_eq!(g.frame(f.sun).unwrap().parent(), Some(f.sector));
        for (_, p) in &f.planets {
            assert_eq!(g.frame(*p).unwrap().parent(), Some(f.sun));
            assert_eq!(g.frame(*p).unwrap().level(), Some(FrameLevel::Planet));
        }

        // 名字都写上了（否则宿主日志里全是 id）。
        assert_eq!(g.frame(f.sun).unwrap().name(), Some("Sun"));
        assert_eq!(
            g.frame(f.planet(CelestialBodyId::Mars).unwrap())
                .unwrap()
                .name(),
            Some("Mars")
        );
        assert_eq!(g.frame(f.domain).unwrap().name(), Some("本星系群"));
        assert_eq!(g.frame(f.sector).unwrap().name(), Some("猎户臂"));

        // 域/星域元数据必须真的挂上（不只是建了帧）。
        let entry = g.frame(f.domain).unwrap().domain_entry().expect("domain");
        assert_eq!(entry.edge_exp(), 80);
        assert_eq!(
            g.frame(f.sector).unwrap().sector().map(|(_, e)| e),
            Some(53)
        );
    }

    /// 行星原点必须等于星历算出的 J2000 日心位置。
    #[test]
    fn planet_origins_come_from_the_ephemeris() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        for (id, frame) in &f.planets {
            let body = solar_system_body(*id).expect("in table");
            let want = heliocentric_position(body, 0.0).expect("state");
            let origin = w.frames().graph().frame(*frame).unwrap().origin();
            let (x, y, z) = origin.xyz();
            // `Offset` 用 f64 对存，所以这里按相对误差比。
            let scale = want.length().max(1.0);
            assert!(
                (x - want.x).abs() / scale < 1e-12,
                "{id:?} x: {x} vs {}",
                want.x
            );
            assert!((y - want.y).abs() / scale < 1e-12, "{id:?} y");
            assert!((z - want.z).abs() / scale < 1e-12, "{id:?} z");
            // 距离量级检查：行星不可能在太阳中心，也不可能在 1e15 m 之外。
            assert!(
                (want.length() / AU_METERS) > 0.3 && (want.length() / AU_METERS) < 31.0,
                "{id:?} is {} au from the Sun",
                want.length() / AU_METERS
            );
        }
    }

    /// 倾角必须进姿态，而且是**倾角**不是轨道倾角。
    #[test]
    fn obliquity_reaches_the_frame_rotation() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");

        // 地球 23.4°：季节角。
        let earth = f.planet(CelestialBodyId::Earth).unwrap();
        let got = obliquity_from(&w, earth).abs();
        assert!(
            (got - 23.4).abs() < 0.2,
            "Earth's axial tilt must be 23.4°, got {got}"
        );

        // 天王星 97.8°：躺着转。这条能抓住「用了轨道倾角而不是自转轴倾角」——
        // 天王星的轨道倾角是 0.77°，差了两个数量级。
        let uranus = f.planet(CelestialBodyId::Uranus).unwrap();
        let got = obliquity_from(&w, uranus).abs();
        assert!(
            (got - 97.8).abs() < 0.2,
            "Uranus' axial tilt must be 97.8°, got {got} (its ORBITAL inclination is 0.77°; \
             confusing the two is the classic mistake)"
        );

        // 水星 0.034°：几乎为 0，但不是没设（四元数 w≈1）。
        let mercury = f.planet(CelestialBodyId::Mercury).unwrap();
        assert!(obliquity_from(&w, mercury).abs() < 0.1);
    }

    /// 角速度必须等于恒星自转速率，符号与周期一致。
    #[test]
    fn spin_reaches_the_frame_angular_velocity() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        let g = w.frames().graph();

        for (id, frame) in &f.planets {
            let body = solar_system_body(*id).unwrap();
            let omega = g.frame(*frame).unwrap().angular_velocity();
            assert_eq!(
                omega.x, 0.0,
                "{id:?}: the spin axis is z (after the tilt), not x"
            );
            assert_eq!(omega.y, 0.0, "{id:?}");
            assert!(
                (omega.z - body.rotation_rate()).abs() < 1e-15,
                "{id:?}: omega.z {} must equal the sidereal rate {}",
                omega.z,
                body.rotation_rate()
            );
        }

        // 逆向自转：金星与天王星必须是负的。
        for id in [CelestialBodyId::Venus, CelestialBodyId::Uranus] {
            let frame = f.planet(id).unwrap();
            assert!(
                g.frame(frame).unwrap().angular_velocity().z < 0.0,
                "{id:?} rotates retrograde; omega.z must be negative"
            );
        }
        // 太阳也在转。
        assert!(g.frame(f.sun).unwrap().angular_velocity().z > 0.0);
    }

    /// 推进时间：原点跟着走，且与独立算的一致。
    #[test]
    fn advancing_time_moves_the_planets() {
        let mut a = world();
        let fa = build_solar_system(&mut a, 0.0).expect("build at J2000");
        let mut b = world();
        // 半年之后。
        let fb = build_solar_system(&mut b, 182.625).expect("build half a year later");

        let earth_a = fa.planet(CelestialBodyId::Earth).unwrap();
        let earth_b = fb.planet(CelestialBodyId::Earth).unwrap();
        let (ax, ay, az) = a.frames().graph().frame(earth_a).unwrap().origin().xyz();
        let (bx, by, bz) = b.frames().graph().frame(earth_b).unwrap().origin().xyz();

        let moved = ((ax - bx).powi(2) + (ay - by).powi(2) + (az - bz).powi(2)).sqrt();
        // 半年后地球应当走到轨道另一侧：位移约等于轨道直径 2 au。
        assert!(
            (moved / AU_METERS - 2.0).abs() < 0.15,
            "Earth must move about 2 au in half a year; got {} au",
            moved / AU_METERS
        );

        // 独立复核：与星历自己算的位置一致。
        let want =
            heliocentric_position(solar_system_body(CelestialBodyId::Earth).unwrap(), 182.625)
                .unwrap();
        assert!((bx - want.x).abs() / AU_METERS < 1e-9);
    }

    /// 世界能真的跑起来：建完之后 `step` 不 panic，并且帧帧状态自洽。
    #[test]
    fn the_built_world_can_step() {
        let mut w = world();
        let f = build_solar_system(&mut w, 0.0).expect("build");
        // 挂一个天体源，让引力真的存在。
        let mut cel = mps_cosmos::gravity::CelestialSource::new(
            mps_formula::celestial_data::get_celestial_body(CelestialBodyId::Sun),
            0,
        );
        cel.frame = Some(f.sun);
        w.add_celestial(cel);

        for _ in 0..10 {
            w.step(1.0);
        }
        // 时间戳推进了。
        assert!(w.timestamp() > 0, "the world clock must advance");
        // 帧图仍然自洽。
        assert_eq!(
            w.frames().graph().frame(f.sun).unwrap().level(),
            Some(FrameLevel::Star)
        );
    }

    /// 追加语义：在已有世界上再建一次，两份帧树共存而不是覆盖。
    #[test]
    fn building_twice_appends_instead_of_replacing() {
        let mut w = world();
        let first = build_solar_system(&mut w, 0.0).expect("build #1");
        let count_after_first = w.frames().graph().len();
        let second = build_solar_system(&mut w, 0.0).expect("build #2");
        assert_eq!(
            w.frames().graph().len(),
            count_after_first * 2,
            "both trees must be present"
        );
        assert_ne!(
            first.universe, second.universe,
            "the roots are distinct frames"
        );
    }
}
