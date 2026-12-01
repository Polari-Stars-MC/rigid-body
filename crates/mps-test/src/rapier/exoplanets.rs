//! `mps_formula::exoplanets` 测试 —— 系外行星数据的守门。
//!
//! 五组断言：
//!
//! 1. **开普勒第三定律交叉校验母恒星 GM**：用行星的 `a` 与 `T` 反推 `4π²a³/T²`，
//!    与 `stellar_bodies` 里由质量算出的 `GM` 对比。这是**两条独立路径**互相验证
//!    ——行星根数与恒星质量必须自洽。
//! 2. **同一宿主的反推 GM 彼此一致**：TRAPPIST-1 的 7 颗行星各自反推，结果必须
//!    收敛到同一个值（这检验的是「数据来自同一篇文献、彼此自洽」）。
//! 3. **倾角接近 90°**：凌星法的观测选择效应。
//! 4. **物理量级**：半径/质量/平衡温度/偏心率在合理范围。
//! 5. **查询入口**与表结构一致。

mod tests {
    use mps_formula::exoplanets::{
        DATA_SNAPSHOT, EARTH_MASS_KG, EARTH_RADIUS_M, EXOPLANETS, exoplanet_by_name, exoplanets_of,
        host_stars,
    };
    use mps_formula::stellar_bodies::stellar_body;

    /// **行星根数反推的 GM** 必须与**恒星质量算出的 GM** 一致。
    ///
    /// 这是本模块最有价值的一条：它把两张**独立采集**的表（星表的质量、系外行星
    /// 表的轨道）钉在一起。若哪一边的数字抄错，这里会立刻露出来。
    ///
    /// 容差分档，因为数据来源的精度本来就不同：
    ///
    /// | 系统 | 实测残差 | 容差 | 原因 |
    /// | --- | --- | --- | --- |
    /// | TRAPPIST-1 | 2.1e-3 – 3.0e-3 | 5e-3 | 凌星 + TTV，最精确 |
    /// | Proxima Cen | 9e-5 – 2.2e-4 | 5e-3 | 凌星候选 + RV |
    /// | Teegarden's Star | 3.5e-2 – 4.2e-2 | 5e-2 | **纯 RV**，质量不确定度 ~10% |
    ///
    /// Teegarden's Star 的 4% 不是错误：径向速度只能给**质量下限**（`m·sin i`），
    /// 而它的倾角未知——所以「质量」与「由开普勒定律暗示的质量」本来就不该精确相等。
    #[test]
    fn implied_host_gm_agrees_with_the_stellar_catalogue() {
        let mut checked = 0;
        for p in EXOPLANETS {
            let implied = p.implied_host_gm().expect("GM from orbit");
            let Some(star) = stellar_body(p.host_name) else {
                panic!(
                    "{}: host {:?} is not in the stellar catalogue — add it to \
                     `galaxy_data` or remove the planet",
                    p.name, p.host_name
                );
            };
            let rel = (implied - star.gm).abs() / star.gm;
            // Teegarden's Star 是纯 RV 系统（只有质量下限），容差放宽。
            let tol = if p.host_name == "Teegarden's Star" {
                5e-2
            } else {
                5e-3
            };
            assert!(
                rel < tol,
                "{}: Kepler's third law gives host GM={implied:.6e} but the stellar \
                 catalogue says {:.6e} (relative difference {rel:.3e}, tolerance {tol:.1e}). \
                 A wrong semi-major axis, period, or stellar mass shows up here.",
                p.name,
                star.gm
            );
            checked += 1;
        }
        assert_eq!(
            checked,
            EXOPLANETS.len(),
            "every planet must be cross-checked"
        );
    }

    /// **同一宿主的行星反推的 GM 必须彼此一致**。
    ///
    /// TRAPPIST-1 的 7 颗行星来自同一篇文献、同一个恒星质量，所以 `4π²a³/T²` 对每
    /// 一颗都该给出同一个数。不一致说明某颗的 `a` 或 `T` 抄错了——而单看一颗是
    /// 发现不了的（它的 `a` 与 `T` 可能**一起**错，比例自洽）。
    #[test]
    fn planets_of_the_same_host_imply_the_same_stellar_mass() {
        for host in host_stars() {
            let gms: Vec<f64> = exoplanets_of(host)
                .filter_map(|p| p.implied_host_gm())
                .collect();
            if gms.len() < 2 {
                continue;
            }
            let mean = gms.iter().sum::<f64>() / gms.len() as f64;
            // 容差分档：**凌星系统**的  与 T 都来自同一套凌星计时，彼此必须
            // 收敛到 1% 以内；而**纯径向速度系统**（Teegarden's Star）的  由
            // T 与一个不确定度 10% 的恒星质量导出，两颗行星各用各的文献值，
            // 相差 4% 是数据的真实状态，不是抄错。
            let tol = if host == "Teegarden's Star" {
                5e-2
            } else {
                1e-2
            };
            for (p, gm) in exoplanets_of(host).zip(gms.iter()) {
                let rel = (gm - mean).abs() / mean;
                assert!(
                    rel < tol,
                    "{}: implied host GM {gm:.6e} deviates {rel:.2e} from the host's mean \
                     {mean:.6e} (tolerance {tol:.1e}) — one of this planet's elements is \
                     probably wrong",
                    p.name
                );
            }
        }
        // TRAPPIST-1 必须有 7 颗（这是它被收录的理由）。
        assert_eq!(exoplanets_of("TRAPPIST-1").count(), 7);
    }

    /// 倾角必须接近 90°（凌星法的观测选择效应）。
    ///
    /// 这不是「行星都这样」，而是「只有这样的行星能被凌星法看到」。写数据时要清楚
    /// 这一点：本表里的系统都是侧向的，正面朝向的系统**不在**这张表里。
    #[test]
    fn inclinations_reflect_the_transit_selection_effect() {
        for p in EXOPLANETS {
            assert!(
                (85.0..=90.0).contains(&p.inclination_deg),
                "{}: inclination {}° must be near 90° — a transiting planet's orbit is \
                 seen edge-on. A value far from 90° means the planet would not transit.",
                p.name,
                p.inclination_deg
            );
        }
        // 至少有一顆是真的凌星测量（< 89.9°），不是全填 90.0 的占位值。
        assert!(
            EXOPLANETS.iter().any(|p| p.inclination_deg < 89.9),
            "some entries must carry real transit-fit inclinations, not just the 90.0 placeholder"
        );
    }

    /// 物理量级合理。
    #[test]
    fn physical_parameters_are_plausible() {
        for p in EXOPLANETS {
            assert!(
                (0.001..1.0).contains(&p.semi_major_axis_au),
                "{}: a = {} au is implausible for these systems (all are compact)",
                p.name,
                p.semi_major_axis_au
            );
            assert!(
                (0.0..0.5).contains(&p.eccentricity),
                "{}: e = {} — TRAPPIST-1 and Proxima are near-circular",
                p.name,
                p.eccentricity
            );
            assert!(
                p.orbital_period_days > 0.5 && p.orbital_period_days < 100.0,
                "{}: period {} d",
                p.name,
                p.orbital_period_days
            );
            assert!(
                (0.2..3.0).contains(&p.radius_earth),
                "{}: radius {} R⊕ — these are Earth-sized planets",
                p.name,
                p.radius_earth
            );
            if let Some(m) = p.mass_earth {
                assert!(
                    (0.1..10.0).contains(&m),
                    "{}: mass {m} M⊕ — all catalogued planets are terrestrial-sized",
                    p.name
                );
                // 质量-半径关系：类地行星大致 R ∝ M^0.3，容差宽松（不同成分差异大）。
                let expected_r = m.powf(0.3);
                let ratio = p.radius_earth / expected_r;
                assert!(
                    (0.6..1.6).contains(&ratio),
                    "{}: R={} R⊕ vs M^0.3={expected_r:.2} (ratio {ratio:.2}) — a wrong \
                     mass or radius shows up here",
                    p.name,
                    p.radius_earth
                );
            }
            if let Some(t) = p.equilibrium_temperature_k {
                assert!((100.0..1000.0).contains(&t), "{}: Teq = {t} K", p.name);
            }
            // 单位换算。
            assert!((p.radius_meters() / p.radius_earth - EARTH_RADIUS_M).abs() < 1.0);
            if let Some(kg) = p.mass_kg() {
                assert!((kg / EARTH_MASS_KG - p.mass_earth.unwrap()).abs() < 1e-9);
            }
        }
    }

    /// 查询入口。
    #[test]
    fn lookup_and_host_grouping() {
        assert_eq!(EXOPLANETS.len(), 11);
        assert_eq!(
            exoplanet_by_name("trappist-1 e").map(|p| p.name),
            Some("TRAPPIST-1 e"),
            "case-insensitive"
        );
        assert!(exoplanet_by_name("Kepler-452b").is_none());

        let hosts = host_stars();
        assert_eq!(
            hosts,
            vec!["Proxima Centauri", "TRAPPIST-1", "Teegarden's Star"]
        );
        // 每个宿主的行星数加起来 == 表长。
        let total: usize = hosts.iter().map(|h| exoplanets_of(h).count()).sum();
        assert_eq!(total, EXOPLANETS.len());
        // 每个宿主都在星表里（否则 `implied_host_gm` 的交叉校验做不了）。
        for h in &hosts {
            assert!(
                stellar_body(h).is_some(),
                "{h} must be in the stellar catalogue for cross-validation"
            );
        }
        assert!(!DATA_SNAPSHOT.is_empty());
    }

    /// 潮汐锁定判据（不是观测结论，是「这个量级下会锁住」的提示）。
    #[test]
    fn tidal_locking_helper() {
        // TRAPPIST-1 b：1.5 日、近圆 → 应当判为可能锁定。
        let b = exoplanet_by_name("TRAPPIST-1 b").unwrap();
        assert!(b.likely_tidally_locked());
        // 造一个「长周期 + 高偏心」的反例。
        let mut not_locked = *b;
        not_locked.orbital_period_days = 50.0;
        not_locked.eccentricity = 0.3;
        assert!(!not_locked.likely_tidally_locked());
    }
}
