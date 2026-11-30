//! `mps_formula::ephemeris_bodies` 测试 —— 卫星与矮行星预置数据的守门。
//!
//! 四组断言：
//!
//! 1. **开普勒第三定律**逐颗校验卫星轨道（这是抓到 6 颗周期抄错的那条判据）；
//! 2. **逆行天体**的符号（Triton）与倾角自洽；
//! 3. **潮汐锁定**：卫星自转周期应等于轨道周期；
//! 4. **矮行星**的轨道与自转量级合理。

mod tests {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    use mps_formula::ephemeris_bodies::{
        DWARF_PLANETS, ORBITERS, dwarf_planet_by_name, orbiter_by_name, orbiters_of,
    };

    /// 父天体的 `GM`。
    fn parent_gm(name: &str) -> Option<f64> {
        Some(match name {
            "Earth" => get_celestial_body(CelestialBodyId::Earth).gm,
            "Mars" => get_celestial_body(CelestialBodyId::Mars).gm,
            "Jupiter" => get_celestial_body(CelestialBodyId::Jupiter).gm,
            "Saturn" => get_celestial_body(CelestialBodyId::Saturn).gm,
            "Uranus" => get_celestial_body(CelestialBodyId::Uranus).gm,
            "Neptune" => get_celestial_body(CelestialBodyId::Neptune).gm,
            // 冥王星不在 `CelestialBodyId` 里，用 JPL SBDB 的 GM。
            "Pluto" => 8.71e11,
            _ => return None,
        })
    }

    /// **开普勒第三定律**：`a³ = GM·T²/4π²`。
    ///
    /// 这条判据在开发期抓到了 6 颗卫星的周期抄错（偏差 ~15.7%，且是同一个常数，
    /// 说明是从别处整段复制过来的）。单看「周期是几万秒」是发现不了的。
    ///
    /// 容差 1%：数据表本身是平均值（偏心率会让瞬时周期在平均附近摆动），
    /// 而 `a` 与 `T` 来自不同来源的四舍五入。
    #[test]
    fn satellite_orbits_satisfy_keplers_third_law() {
        let mut checked = 0;
        for m in ORBITERS {
            let Some(gm) = parent_gm(m.parent_name) else {
                continue;
            };
            let t = m.period();
            let a_calc = (gm * t * t / (4.0 * std::f64::consts::PI * std::f64::consts::PI)).cbrt();
            let rel = (a_calc - m.semi_major_axis).abs() / m.semi_major_axis;
            // 双星系统的卫星（Charon 绕的是冥王星-冥卫质心，不是冥王星中心）
            // 用「绕父天体中心」的公式必然偏几个百分点。放行但记下来。
            let tol = if m.name == "Charon" { 0.05 } else { 0.01 };
            assert!(
                rel < tol,
                "{}: Kepler's third law gives a={a_calc:.4e} m but the table says \
                 {:.4e} m (relative difference {rel:.3e}). A wrong orbital period or a \
                 wrong parent GM shows up here.",
                m.name,
                m.semi_major_axis
            );
            checked += 1;
        }
        assert_eq!(
            checked,
            ORBITERS.len(),
            "every orbiter must have a known parent"
        );
    }

    /// 逆行天体：Triton 是太阳系唯一一颗大型逆行卫星。
    #[test]
    fn retrograde_bodies_are_flagged_consistently() {
        let triton = orbiter_by_name("Triton").expect("Triton");
        assert!(
            triton.retrograde(),
            "Triton orbits retrograde; its period must be negative"
        );
        assert!(
            triton.orbital_inclination_deg > 90.0,
            "Triton's inclination (156.885°) is > 90°, consistent with retrograde; got {}",
            triton.orbital_inclination_deg
        );
        assert!(
            triton.sidereal_rotation_period_s < 0.0,
            "Triton is tidally locked AND retrograde, so its spin period is negative too"
        );
        assert!(
            triton.rotation_rate() < 0.0,
            "a negative period must give a negative angular velocity"
        );

        // 其它卫星都不是逆行。
        for m in ORBITERS.iter().filter(|m| m.name != "Triton") {
            assert!(
                !m.retrograde(),
                "{} has a negative orbital period but is not a known retrograde moon",
                m.name
            );
        }
    }

    /// 潮汐锁定：自转周期 == 轨道周期（符号也一致）。
    ///
    /// 例外是 Nereid（非同步自转）和 Iapetus（部分锁定）。
    #[test]
    fn tidally_locked_moons_rotate_once_per_orbit() {
        const EXCEPTIONS: &[&str] = &["Nereid", "Iapetus"];
        for m in ORBITERS {
            if EXCEPTIONS.contains(&m.name) {
                continue;
            }
            assert_eq!(
                m.sidereal_rotation_period_s.to_bits(),
                m.orbital_period.to_bits(),
                "{} is tidally locked: its spin period must equal its orbital period",
                m.name
            );
        }
        // Nereid 确实不同步（这是一条独立的知识点，不是抄漏）。
        let nereid = orbiter_by_name("Nereid").unwrap();
        assert_ne!(
            nereid.sidereal_rotation_period_s.to_bits(),
            nereid.orbital_period.to_bits(),
            "Nereid is not tidally locked"
        );
    }

    /// 名字查询与父子关系。
    #[test]
    fn name_lookup_and_parentage() {
        assert_eq!(orbiter_by_name("titan").map(|m| m.name), Some("Titan"));
        assert!(orbiter_by_name("Nibiru").is_none());

        let jupiters: Vec<&str> = orbiters_of("Jupiter").map(|m| m.name).collect();
        assert!(jupiters.contains(&"Io"));
        assert!(jupiters.contains(&"Europa"));
        assert!(jupiters.contains(&"Ganymede"));
        assert!(jupiters.contains(&"Callisto"));
        assert_eq!(jupiters.len(), 4, "the four Galilean satellites");

        let saturns: Vec<&str> = orbiters_of("Saturn").map(|m| m.name).collect();
        assert!(saturns.contains(&"Titan"));
        assert!(saturns.contains(&"Enceladus"));
        assert!(saturns.len() >= 6, "the principal Saturnian moons");

        // 每颗卫星的父天体都必须是已知名字（防拼错）。
        for m in ORBITERS {
            assert!(
                parent_gm(m.parent_name).is_some(),
                "{} has an unknown parent {:?}",
                m.name,
                m.parent_name
            );
        }
    }

    /// 矮行星 / 小行星：量级与自洽性。
    #[test]
    fn dwarf_planets_are_physically_plausible() {
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        assert_eq!(DWARF_PLANETS.len(), 6);

        // Ceres 是小行星带天体：半长轴 ~2.77 au。
        let ceres = dwarf_planet_by_name("Ceres").expect("Ceres");
        let au = 1.495_978_707e11;
        assert!(
            (ceres.semi_major_axis / au - 2.77).abs() < 0.05,
            "Ceres orbits at 2.77 au; got {}",
            ceres.semi_major_axis / au
        );
        // 开普勒第三定律同样适用（这里 `orbital_period` 是绕太阳的）。
        let a_calc = (sun * ceres.orbital_period * ceres.orbital_period
            / (4.0 * std::f64::consts::PI * std::f64::consts::PI))
            .cbrt();
        let rel = (a_calc - ceres.semi_major_axis).abs() / ceres.semi_major_axis;
        assert!(rel < 0.01, "Ceres: Kepler's third law mismatch {rel:.3e}");

        // Pluto：119.5° 倾角 + 逆行自转（与 Charon 潮汐锁定）。
        let pluto = dwarf_planet_by_name("Pluto").expect("Pluto");
        assert!(pluto.obliquity_deg > 90.0, "Pluto is nearly upside down");
        assert!(
            pluto.sidereal_rotation_period_s < 0.0,
            "Pluto's spin period is negative, consistent with its 119.5° tilt"
        );

        // 每颗矮行星的自转周期都必须是有限非零。
        for d in DWARF_PLANETS {
            assert!(d.rotation_rate().is_finite(), "{}", d.name);
            assert_ne!(d.rotation_rate(), 0.0, "{}", d.name);
            assert!(d.gm > 0.0 && d.radius > 0.0, "{}", d.name);
            assert_eq!(
                d.sector_index,
                (0, 0, 0),
                "{} is in the solar sector",
                d.name
            );
            assert_eq!(d.sector_edge_exp, 53, "{}", d.name);
        }
        assert!(dwarf_planet_by_name("Vesta").is_some());
        assert!(dwarf_planet_by_name("Eris").is_some());
        assert!(dwarf_planet_by_name("Nibiru").is_none());
    }

    /// 圆轨速度辅助函数：`v = sqrt(GM/a)`。
    #[test]
    fn circular_speed_helper_sanity() {
        let moon = orbiter_by_name("Moon").unwrap();
        let earth_gm = get_celestial_body(CelestialBodyId::Earth).gm;
        let v = moon.circular_speed_around(earth_gm).expect("speed");
        // 月球轨道速度 ~1.022 km/s。
        assert!(
            (v - 1022.0).abs() < 10.0,
            "the Moon's orbital speed is ~1.022 km/s; got {v:.1} m/s"
        );
        // 自身 GM 不能当父 GM 用（那是 1/81 的关系，速度差 9 倍）。
        assert!(moon.circular_speed_around(0.0).is_none());
        assert!(moon.circular_speed_around(-1.0).is_none());

        // 矮行星用太阳 GM。
        let sun = get_celestial_body(CelestialBodyId::Sun).gm;
        let v_ceres = dwarf_planet_by_name("Ceres")
            .unwrap()
            .mean_speed(sun)
            .unwrap();
        // 谷神星轨道速度 ~17.9 km/s。
        assert!(
            (v_ceres - 17_900.0).abs() < 500.0,
            "Ceres' orbital speed is ~17.9 km/s; got {:.0} m/s",
            v_ceres
        );
    }

    /// 编译期钉住表形状。
    const _: () = {
        assert!(ORBITERS.len() == 22);
        assert!(DWARF_PLANETS.len() == 6);
    };
}
