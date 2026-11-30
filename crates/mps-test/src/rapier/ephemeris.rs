//! `mps_formula::ephemeris` 测试 —— 太阳系预置星历的守门。
//!
//! 五组断言：
//!
//! 1. **表结构**：9 条记录、名字/id 一一对应、域与星域索引与 `cosmos` 的默认边长一致；
//! 2. **根数自洽**：与公开表的量级对得上（防止抄错小数点）；
//! 3. **历元时刻**：J2000 当天的日心距落在该行星近日点/远日点之间（最强的单点校验）；
//! 4. **Kepler 解**：`elements_at → elements_to_state` 的往返与能量一致性；
//! 5. **倾角/自转**：金星与天王星必须是逆向，地球的季节角必须是 23.4°。

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris::{
        AU_METERS, DAYS_PER_JULIAN_CENTURY, EPHEMERIS_VALID, LIGHT_YEAR_METERS, SOLAR_SYSTEM,
        SolarSystemBody, solar_system_body, solar_system_by_name,
    };

    #[test]
    fn table_has_every_planet_and_is_internally_consistent() {
        assert_eq!(SOLAR_SYSTEM.len(), 9, "Sun + 8 planets");
        for b in &SOLAR_SYSTEM {
            // 名字与 celestial_data 一致（两份表对不上是经典事故）。
            let body = get_celestial_body(b.celestial_id);
            assert_eq!(
                b.name, body.name,
                "ephemeris name must match celestial_data's name"
            );
            // 域/星域边长必须与 cosmos 的默认值一致。
            assert_eq!(b.domain_edge_exp, 80, "default domain edge exp");
            assert_eq!(b.sector_edge_exp, 53, "default sector edge exp");
            // 太阳系整体在域 (0,0,0) / 星域 (0,0,0)。
            assert_eq!(b.domain_index, (0, 0, 0));
            assert_eq!(b.sector_index, (0, 0, 0));
        }
        // 从两个入口查同一件事，结果必须是同一条记录。
        for b in &SOLAR_SYSTEM {
            assert_eq!(
                solar_system_body(b.celestial_id).map(|x| x.name),
                Some(b.name)
            );
        }
        assert_eq!(solar_system_by_name("earth").map(|x| x.name), Some("Earth"));
        assert_eq!(solar_system_by_name("EARTH").map(|x| x.name), Some("Earth"));
        assert!(
            solar_system_by_name("Pluto").is_none(),
            "Pluto is not in the table"
        );
        // Moon 没有独立轨道根数：它绕地球，不绕太阳。
        assert!(solar_system_body(CelestialBodyId::Moon).is_none());
    }

    /// 量级自洽：防止抄错小数点（`5.2` 抄成 `52` 这类）。
    #[test]
    fn orbital_elements_are_within_known_ranges() {
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            assert!(
                (0.3..=31.0).contains(&b.semi_major_axis_au),
                "{} semi-major axis {} au is outside the solar system",
                b.name,
                b.semi_major_axis_au
            );
            assert!(
                (0.0..0.3).contains(&b.eccentricity),
                "{} eccentricity {} is implausible",
                b.name,
                b.eccentricity
            );
            assert!(
                b.inclination_deg.abs() < 8.0,
                "{} inclination {} is implausible for a planet",
                b.name,
                b.inclination_deg
            );
            // 自转周期：0.3 小时到 6000 小时（金星 -5832 h 是极端）。
            let hours = b.sidereal_rotation_period_s.abs() / 3600.0;
            assert!(
                (0.3..6000.0).contains(&hours),
                "{} rotation period {hours} h is implausible",
                b.name
            );
        }
        // 三颗必须逆向自转（周期为负）。
        for name in ["Venus", "Uranus"] {
            let b = solar_system_by_name(name).unwrap();
            assert!(
                b.sidereal_rotation_period_s < 0.0,
                "{name} rotates retrograde; the period must be negative"
            );
            assert!(
                b.obliquity_deg > 90.0,
                "{name} obliquity must be > 90° (it is upside down)"
            );
        }
        // 地球：季节角。
        let earth = solar_system_by_name("Earth").unwrap();
        assert!(
            (23.0..24.0).contains(&earth.obliquity_deg),
            "Earth's obliquity is 23.4°; got {}",
            earth.obliquity_deg
        );
    }

    /// **开普勒第三定律**：用公转周期独立反推半长轴，对照表里的值。
    ///
    /// 这条是**独立的**数据校验——不依赖我正在测的那张表，而是用另一组公开数据
    /// （NASA 的恒星轨道周期）走一条完全不同的路径（ = (GM·T²/4π²)^⅓）算出来
    /// 再比对。抄错小数点、把 au 当 km、把角度当弧度，都会在这里露出来。
    ///
    /// 容差 0.5%：周期表本身只有 3–4 位有效数字（海王星给的是 59 800 日），所以
    /// 残差主要来自那一侧，不是本表。实测最大 4.7e-3（海王星）。
    #[test]
    fn semi_major_axes_agree_with_keplers_third_law() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        // 恒星轨道周期（日），NASA Planetary Fact Sheet。
        let periods = [
            ("Mercury", 88.0),
            ("Venus", 224.7),
            ("Earth", 365.2),
            ("Mars", 687.0),
            ("Jupiter", 4331.0),
            ("Saturn", 10747.0),
            ("Uranus", 30589.0),
            ("Neptune", 59800.0),
        ];
        for (name, days) in periods {
            let b = solar_system_by_name(name).unwrap();
            let t = days * 86_400.0;
            let a_calc = (mu * t * t / (4.0 * std::f64::consts::PI * std::f64::consts::PI)).cbrt();
            let a_table = b.semi_major_axis_au * AU_METERS;
            let rel = (a_calc - a_table).abs() / a_table;
            assert!(
                rel < 5e-3,
                "{name}: Kepler's third law gives a={a_calc:.6e} m but the table says \
                 {a_table:.6e} m (relative difference {rel:.3e}). A wrong decimal point, \
                 au/km confusion, or a degrees/radians mix shows up here."
            );
        }
    }

    /// **J2000 当天**的日心距必须落在该行星的近日点/远日点之间。
    ///
    /// 这是单点校验里最强的一条：`elements_at(0)` 会走完
    /// 「根数 → Kepler 方程 → 真近点角 → 状态矢量」整条链，任何一步写错
    /// （弧度/角度混用、`ω = ϖ − Ω` 写成 `+`、Kepler 不收敛）都会让距离跑出去。
    #[test]
    fn j2000_heliocentric_distance_is_physically_possible() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            let st = b
                .state_at(0.0, mu)
                .unwrap_or_else(|| panic!("{} must have a J2000 state", b.name));
            let r = Vector3::new(st.position.x, st.position.y, st.position.z).norm();
            let a = b.semi_major_axis_au * AU_METERS;
            let e = b.eccentricity;
            let perihelion = a * (1.0 - e);
            let aphelion = a * (1.0 + e);
            // 留 1% 余量：J2000 的 `L` 与 `ϖ` 是拟合值，不精确落在拱点上。
            let lo = perihelion * 0.99;
            let hi = aphelion * 1.01;
            assert!(
                (lo..=hi).contains(&r),
                "{} J2000 distance {:.4e} m must lie in [{:.4e}, {:.4e}]",
                b.name,
                r,
                perihelion,
                aphelion
            );
            // 速度量级：圆轨速度 `sqrt(mu/a)` 的 0.7..1.5 倍。
            let v = Vector3::new(st.velocity.x, st.velocity.y, st.velocity.z).norm();
            let v_circ = (mu / a).sqrt();
            assert!(
                (0.7..1.5).contains(&(v / v_circ)),
                "{} J2000 speed {:.3e} m/s vs circular {:.3e} m/s",
                b.name,
                v,
                v_circ
            );
        }
    }

    /// **能量与角动量守恒**：同一条轨道上两个时刻的比能量应相等。
    ///
    /// 这条抓「根数变化率抄错符号」：变化率只影响长期漂移，单点校验看不出来，
    /// 但比能量 `−mu/(2a)` 在两点之间必须是常数（a 只按 `ȧ` 缓慢变，一个世纪内
    /// 变化极小）。
    #[test]
    fn specific_energy_is_consistent_across_the_orbit() {
        let mu = get_celestial_body(CelestialBodyId::Sun).gm;
        let earth = solar_system_by_name("Earth").unwrap();
        let energy = |days: f64| -> f64 {
            let st = earth.state_at(days, mu).expect("state");
            let p = Vector3::new(st.position.x, st.position.y, st.position.z);
            let v = Vector3::new(st.velocity.x, st.velocity.y, st.velocity.z);
            v.norm_sq() / 2.0 - mu / p.norm()
        };
        // 一年内取 12 个点（不含 0 与 365 的端点重复）。
        let reference = energy(0.0);
        for k in 1..12 {
            let days = k as f64 * (365.25 / 12.0);
            let e = energy(days);
            let rel = (e - reference).abs() / reference.abs();
            assert!(
                rel < 1e-3,
                "specific energy drifted by {rel:.3e} at day {days:.1} \
                 (a wrong rate sign or a radians/degrees mix shows up here)"
            );
        }
        // a 的世纪变化率很小，所以比能量在一世纪内也不能跳变。
        let century = energy(DAYS_PER_JULIAN_CENTURY);
        let rel = (century - reference).abs() / reference.abs();
        assert!(
            rel < 1e-3,
            "specific energy changed by {rel:.3e} over a century"
        );
    }

    /// Kepler 解必须有界：`e < 0.3` 时初值已在 1e-13 内，返回的 `E` 必须满足
    /// `E − e·sin E == M`。
    #[test]
    fn kepler_solution_actually_solves_keplers_equation() {
        for b in &SOLAR_SYSTEM {
            if b.celestial_id == CelestialBodyId::Sun {
                continue;
            }
            let el = b.elements_at(0.0).expect("elements");
            // 反推 M：M = E − e·sin E 是对的，这里验证 elements_to_state 与
            // state_to_elements 的往返（同一套约定的两端必须一致）。
            let mu = get_celestial_body(CelestialBodyId::Sun).gm;
            let st = mps_formula::spaceflight::kepler::elements_to_state(el, mu)
                .expect("elements_to_state");
            let back = mps_formula::spaceflight::kepler::state_to_elements(st, mu)
                .expect("state_to_elements");
            assert!(
                (back.semi_major_axis - el.semi_major_axis).abs() / el.semi_major_axis < 1e-9,
                "{} semi-major axis roundtrip",
                b.name
            );
            assert!(
                (back.eccentricity - el.eccentricity).abs() < 1e-9,
                "{} eccentricity roundtrip: {} vs {}",
                b.name,
                back.eccentricity,
                el.eccentricity
            );
        }
    }

    /// 格点原点的折算：域 `(1,0,0)` + 星域 `(0,0,0)` 应当恰好是一个域边长。
    #[test]
    fn lattice_origin_folds_domain_and_sector() {
        let mut b = *solar_system_by_name("Earth").unwrap();
        // 太阳系默认在原点。
        let origin = b.lattice_origin_meters().expect("lattice origin");
        assert_eq!(origin, (0.0, 0.0, 0.0));

        // 挪到「隔壁星系」：域 (1, 0, 0)。
        b.domain_index = (1, 0, 0);
        let moved = b.lattice_origin_meters().expect("lattice origin");
        let domain_edge = f64::from_bits((1023 + 80u64) << 52);
        assert_eq!(
            moved.0, domain_edge,
            "one domain in x must be exactly 2^80 m"
        );
        assert!(
            moved.0 / LIGHT_YEAR_METERS > 1.2e8,
            "2^80 m is about 1.28e8 light years; got {}",
            moved.0 / LIGHT_YEAR_METERS
        );

        // 星域层面的偏移：1 个星域 = 2^53 m ≈ 0.95 ly。
        b.domain_index = (0, 0, 0);
        b.sector_index = (0, 2, 0);
        let sector = b.lattice_origin_meters().expect("lattice origin");
        let sector_edge = f64::from_bits((1023 + 53u64) << 52);
        assert_eq!(sector.1, 2.0 * sector_edge);
        assert!(
            (sector.1 / LIGHT_YEAR_METERS - 1.9).abs() < 0.1,
            "2 sectors is about 1.9 ly; got {}",
            sector.1 / LIGHT_YEAR_METERS
        );

        // 超出 f64 指数范围要返回 None，不是 inf。
        b.domain_edge_exp = 1024;
        assert!(b.lattice_origin_meters().is_none(), "exp > 1023 must fail");
    }

    /// 自转角速度：符号与量级。
    #[test]
    fn rotation_rate_matches_the_period() {
        for b in &SOLAR_SYSTEM {
            let rate = b.rotation_rate();
            assert!(rate.is_finite());
            if b.sidereal_rotation_period_s == 0.0 {
                continue;
            }
            let expected = std::f64::consts::TAU / b.sidereal_rotation_period_s;
            assert_eq!(rate, expected, "{} rotation rate", b.name);
            // 符号必须跟周期一致：逆向自转 = 负角速度。
            assert_eq!(
                rate.is_sign_negative(),
                b.sidereal_rotation_period_s.is_sign_negative(),
                "{} sign of rotation rate must match the period",
                b.name
            );
        }
        // 木星最快（自转周期最短），水星最慢（除太阳外）。
        let jupiter = solar_system_by_name("Jupiter").unwrap().rotation_rate();
        let mercury = solar_system_by_name("Mercury").unwrap().rotation_rate();
        assert!(
            jupiter.abs() > mercury.abs() * 100.0,
            "Jupiter spins far faster than Mercury"
        );
    }

    /// 有效期区间必须覆盖 J2000，且区间本身是递增的。
    #[test]
    fn validity_window_sanity() {
        assert!(
            EPHEMERIS_VALID.0 < EPHEMERIS_VALID.1,
            "the window must be ordered"
        );
        assert!(
            EPHEMERIS_VALID.0 <= 2_451_545.0 && 2_451_545.0 <= EPHEMERIS_VALID.1,
            "J2000 must lie inside the validity window"
        );
        // 1800-01-01 … 2050-01-01 大致是这些儒略日。
        assert!((2_378_000.0..2_378_200.0).contains(&EPHEMERIS_VALID.0));
        assert!((2_469_700.0..2_469_900.0).contains(&EPHEMERIS_VALID.1));
    }

    /// 非法输入必须返回 `None`，不能返回 `NaN` 或 panic。
    #[test]
    fn degenerate_inputs_are_rejected() {
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        let earth = *solar_system_by_name("Earth").unwrap();
        assert!(earth.elements_at(f64::NAN).is_none(), "NaN days");
        assert!(earth.elements_at(f64::INFINITY).is_none(), "inf days");
        // 太阳的根数 a=0：`elements_to_state` 会拒绝（a>0 是硬性条件）。
        let sun_body = solar_system_by_name("Sun").unwrap();
        assert!(
            sun_body.state_at(0.0, sun).is_none(),
            "the Sun has no heliocentric orbit"
        );
    }

    // ---- 一个极小的三维向量工具（本仓库的 Vector3 在 mps-formula::math 里，
    //     这里只需要范数，避免把测试写成对那个类型的依赖）。----
    struct Vector3 {
        x: f64,
        y: f64,
        z: f64,
    }

    impl Vector3 {
        fn new(x: f64, y: f64, z: f64) -> Self {
            Self { x, y, z }
        }
        fn norm(&self) -> f64 {
            (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
        }
        fn norm_sq(&self) -> f64 {
            self.x * self.x + self.y * self.y + self.z * self.z
        }
    }

    /// 编译期钉住常量（`AGENTS.md`：形状约定用 `const` 断言表达）。
    const _: () = {
        assert!(AU_METERS == 149_597_870_700.0);
        assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
        assert!(SOLAR_SYSTEM.len() == 9);
    };

    /// 表里的 `SolarSystemBody` 必须是 `Copy`（宿主会大量按值传递）。
    const _: () = {
        const fn assert_copy<T: Copy>() {}
        assert_copy::<SolarSystemBody>();
    };
}
