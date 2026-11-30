//! `mps_formula::stellar_bodies` 测试 —— 恒星引力源的守门。
//!
//! 五组断言：
//!
//! 1. **GM 换算**与独立公式 `M·M☉·G` 一致（两条路径互校）；
//! 2. **表面重力 `GM/R²`** 落在恒星的物理范围内（这是最强的整体校验）；
//! 3. **半径**与太阳半径成正比且量级正确；
//! 4. **J2..J6 全 0** 且球谐为空（「未测量」而非「测出来是 0」）；
//! 5. **查询入口**与星表顺序对齐。

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, SUN_EQ_RADIUS, SUN_GM, get_celestial_body};
    use mps_formula::galaxy_data::NEARBY_STARS;
    use mps_formula::stellar_bodies::{
        body_from_star, rotation_rate_from_period_days, stellar_bodies, stellar_body,
        stellar_body_at,
    };

    /// 太阳质量（kg），IAU 标称值。
    const SOLAR_MASS_KG: f64 = 1.988_92e30;
    /// 牛顿引力常数（CODATA 2018）。
    const G: f64 = 6.674_30e-11;

    /// `GM = mass_solar × SUN_GM` 必须与 `M × G` 一致。
    ///
    /// 两条路径用的是**不同的常数**（`SUN_GM` 是观测值，`M☉`/`G` 是定义值），
    /// 它们的残差反映的是太阳质量标定的历史版本，约 2.6e-4。容差 1e-3 足够
    /// 抓住「把 `mass_solar` 当 kg 用」这类量级错误。
    #[test]
    fn gm_matches_the_independent_mass_times_g_path() {
        for s in NEARBY_STARS {
            let b = body_from_star(s);
            let direct = s.mass_solar * SOLAR_MASS_KG * G;
            let rel = (b.gm - direct).abs() / direct;
            assert!(
                rel < 1e-3,
                "{}: GM={:.6e} vs M·G={:.6e} (rel {rel:.2e}). \
                 Treating mass_solar as kilograms, or mixing up M☉ and M_earth, shows up here.",
                s.name,
                b.gm,
                direct
            );
        }
    }

    /// **表面重力 `g = GM/R²`** 必须落在恒星的物理范围内。
    ///
    /// 这条是整张表最强的单点校验：它同时约束 `GM`、`R` 与「这是颗恒星」三个事实。
    /// 物理量级：
    ///
    /// | 类型 | g (m/s²) |
    /// | --- | --- |
    /// | 红矮星（M 型） | 1000–2500 |
    /// | 类太阳（G 型） | 200–300 |
    /// | 亚巨星/巨星 | 1–100 |
    /// | 超巨星 | < 1 |
    ///
    /// 范围取 `0.1..=3000`：宽到能容纳超巨星，窄到能抓住「半径当质量」这类错误。
    #[test]
    fn surface_gravity_is_within_the_stellar_range() {
        for b in stellar_bodies() {
            assert!(b.equatorial_radius > 0.0, "{}: zero radius", b.name);
            let g = b.gm / (b.equatorial_radius * b.equatorial_radius);
            assert!(
                (0.1..=3000.0).contains(&g),
                "{}: surface gravity {g:.3} m/s² is outside the stellar range (0.1–3000)",
                b.name
            );
        }
        // 抽查：太阳的 g 是 274 m/s²；类太阳恒星应当在同一量级。
        let sun_g = SUN_GM / (SUN_EQ_RADIUS * SUN_EQ_RADIUS);
        assert!(
            (250.0..=300.0).contains(&sun_g),
            "the Sun's surface gravity is 274 m/s²; got {sun_g:.1}"
        );
        let alpha_cen_a = stellar_body("Alpha Centauri A").expect("Alpha Cen A");
        let g = alpha_cen_a.gm / (alpha_cen_a.equatorial_radius * alpha_cen_a.equatorial_radius);
        assert!(
            (150.0..=300.0).contains(&g),
            "Alpha Centauri A is a G2V star very much like the Sun; got g={g:.1} m/s²"
        );
        // 红矮星的重力比太阳高（半径小得多）。
        let proxima = stellar_body("Proxima Centauri").expect("Proxima");
        let g_red = proxima.gm / (proxima.equatorial_radius * proxima.equatorial_radius);
        assert!(
            g_red > 5.0 * sun_g,
            "M dwarfs have much higher surface gravity than the Sun; got {g_red:.0} vs {sun_g:.0}"
        );
    }

    /// 半径与太阳半径成正比，量级正确。
    #[test]
    fn radii_scale_with_the_solar_radius() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            let want = s.radius_solar * SUN_EQ_RADIUS;
            assert_eq!(
                b.equatorial_radius.to_bits(),
                want.to_bits(),
                "{}: radius must be radius_solar × SUN_EQ_RADIUS",
                b.name
            );
            assert_eq!(b.ref_radius.to_bits(), want.to_bits(), "{}", b.name);
        }
        // 太阳半径本身是 6.957e8 m。
        assert!(
            (6.9e8..=7.0e8).contains(&SUN_EQ_RADIUS),
            "the solar radius is 6.957e8 m; got {SUN_EQ_RADIUS:.4e}"
        );
        // 巨星（大角星）半径应当远大于太阳。
        let arcturus = stellar_body("Arcturus").expect("Arcturus");
        assert!(
            arcturus.equatorial_radius > 20.0 * SUN_EQ_RADIUS,
            "Arcturus is a giant (~25 R☉); got {:.1} R☉",
            arcturus.equatorial_radius / SUN_EQ_RADIUS
        );
    }

    /// J2..J6 与球谐全 0 = **未测量**，不是「测出来是 0」。
    ///
    /// 这条是有意的：给恒星编一个 J2 会让「恒星扁率」变成假精度。将来真有测量
    /// 数据时改 `body_from_star`，这条会红——那正是它的用途。
    #[test]
    fn higher_moments_are_explicitly_zero() {
        for b in stellar_bodies() {
            assert_eq!(b.j2, 0.0, "{}: J2 must be 0 (unmeasured)", b.name);
            assert_eq!(b.j3, 0.0, "{}", b.name);
            assert_eq!(b.j4, 0.0, "{}", b.name);
            assert_eq!(b.j5, 0.0, "{}", b.name);
            assert_eq!(b.j6, 0.0, "{}", b.name);
            assert_eq!(b.max_degree, 0, "{}: no spherical harmonics", b.name);
            assert!(b.c_coeffs.is_empty(), "{}", b.name);
            assert!(b.s_coeffs.is_empty(), "{}", b.name);
            // 恒星没有大气/光压参数。
            assert_eq!(b.surface_density, 0.0, "{}", b.name);
            assert_eq!(b.scale_height, 0.0, "{}", b.name);
            assert_eq!(b.solar_pressure_constant, 0.0, "{}", b.name);
            assert_eq!(b.flattening, 0.0, "{}", b.name);
        }
    }

    /// 自转角速度：与周期一致，非法输入返回 0 而非 NaN。
    #[test]
    fn rotation_rates_are_finite_and_consistent() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            assert!(
                b.rotation_rate.is_finite(),
                "{}: rotation rate must be finite",
                b.name
            );
            assert!(
                b.rotation_rate > 0.0,
                "{}: all catalogued stars rotate",
                b.name
            );
            let want = std::f64::consts::TAU / (s.rotation_period_days * 86_400.0);
            assert!(
                (b.rotation_rate - want).abs() / want < 1e-12,
                "{}: rotation rate {:.6e} vs 2π/T {:.6e}",
                b.name,
                b.rotation_rate,
                want
            );
        }
        // 非法周期 → 0（不是 NaN）。
        assert_eq!(rotation_rate_from_period_days(0.0), 0.0);
        assert_eq!(rotation_rate_from_period_days(-1.0), 0.0);
        assert_eq!(rotation_rate_from_period_days(f64::NAN), 0.0);
        assert_eq!(rotation_rate_from_period_days(f64::INFINITY), 0.0);
        assert!(rotation_rate_from_period_days(1.0) > 0.0);
    }

    /// 查询入口：名字大小写不敏感、下标与星表对齐、未知返回 `None`。
    #[test]
    fn lookup_is_consistent_with_the_catalogue() {
        assert_eq!(stellar_bodies().len(), NEARBY_STARS.len());
        for (i, s) in NEARBY_STARS.iter().enumerate() {
            let b = stellar_body_at(i).expect("by index");
            assert_eq!(b.name, s.name, "index {i} must align with NEARBY_STARS");
            let by_name = stellar_body(s.name).expect("by name");
            assert_eq!(by_name.name, s.name, "by-name and by-index must agree");
        }
        assert_eq!(
            stellar_body("sirius").map(|b| b.name),
            Some("Sirius"),
            "case-insensitive"
        );
        assert!(stellar_body("Betelgeuse").is_none());
        assert!(stellar_body_at(NEARBY_STARS.len()).is_none());

        // 与太阳系天体**不冲突**：行星的 GM 走 `CelestialBodyId`，恒星走这里。
        let sun = get_celestial_body(CelestialBodyId::Sun);
        assert_eq!(sun.gm, SUN_GM);
        // 表里不该有叫 "Sun" 的条目（太阳不是「邻近恒星」，它就是原点）。
        assert!(
            stellar_body("Sun").is_none(),
            "the Sun is not in the catalogue"
        );
    }

    /// GM 与太阳的比值必须等于质量倍数（避免「用 G 而不是 SUN_GM」的混用）。
    #[test]
    fn gm_ratios_equal_mass_ratios() {
        for (b, s) in stellar_bodies().iter().zip(NEARBY_STARS.iter()) {
            let ratio = b.gm / SUN_GM;
            let rel = (ratio - s.mass_solar).abs() / s.mass_solar;
            assert!(
                rel < 1e-12,
                "{}: GM/GM☉={ratio} must equal mass_solar={} exactly (same constant on both sides)",
                b.name,
                s.mass_solar
            );
        }
    }
}
