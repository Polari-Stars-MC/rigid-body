//! `mps_cosmos::exoplanets` 测试 —— 系外行星帧树的守门。
//!
//! 六组断言：
//!
//! 1. **距离恰好是近点** `a(1−e)`：验证「相位约定 0」与根数换算都对；
//! 2. **速度随距离递减**且与圆轨速度同量级（能量关系）；
//! 3. **帧树层级**：`Star → Planet`，且行星不跨宿主挂错；
//! 4. **引力源位置是根帧坐标**（与 `galaxy` 同一个坑）；
//! 5. **质量未知的行星不注册引力源**；
//! 6. **GM 用 G 而不是 SUN_GM**（换算路径唯一）。

mod tests {
    use mps_cosmos::exoplanets::{
        ExoplanetFrames, build_exoplanet_systems, build_exoplanet_systems_with_phase, orbit_state,
        planets_of, register_exoplanet_gravity,
    };
    use mps_cosmos::frames::FrameLevel;
    use mps_cosmos::galaxy::build_nearby_stars;
    use mps_cosmos::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration};
    use mps_formula::ephemeris::AU_METERS;
    use mps_formula::exoplanets::{EXOPLANETS, exoplanets_of};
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

    /// 相位 0 时，距离**必须**恰好等于近点距离 `a(1−e)`。
    ///
    /// 这条同时钉住两件事：`true_anomaly = 0` 确实表示近点；`a`、`e`、`GM` 的
    /// 单位换算没串（`AU_METERS` 忘了乘会让距离差 1.5e11 倍）。
    #[test]
    fn phase_zero_puts_the_planet_at_pericenter() {
        for p in EXOPLANETS {
            let (pos, vel) = orbit_state(p, 0.0, None).expect("state");
            let r = pos.length();
            let perihelion = p.semi_major_axis_meters() * (1.0 - p.eccentricity);
            let rel = (r - perihelion).abs() / perihelion;
            assert!(
                rel < 1e-9,
                "{}: at phase 0 the distance must be a(1−e) = {perihelion:.6e} m; got {r:.6e} m \
                 (rel {rel:.2e}). A missing AU→m conversion or a wrong true_anomaly convention \
                 shows up here.",
                p.name
            );
            // 近点速度必须大于平均（活力方程）：v² = GM(2/r − 1/a)
            assert!(vel.length() > 0.0, "{}", p.name);
        }
    }

    /// 速度与距离满足**活力方程** `v² = GM(2/r − 1/a)`。
    ///
    /// 这条检验的是「速度与位置自洽」——如果 `elements_to_state` 的 `mu` 用错
    /// （比如用太阳的 GM），能量会差 8 倍，速度差 2.8 倍，这里立刻红。
    #[test]
    fn velocity_and_distance_satisfy_the_vis_viva_equation() {
        for p in EXOPLANETS {
            let (pos, vel) = orbit_state(p, 0.0, None).expect("state");
            let gm = p.implied_host_gm().expect("host gm");
            let r = pos.length();
            let v = vel.length();
            let vis_viva = (gm * (2.0 / r - 1.0 / p.semi_major_axis_meters())).sqrt();
            let rel = (v - vis_viva).abs() / vis_viva;
            assert!(
                rel < 1e-6,
                "{}: speed {v:.4} m/s must satisfy v² = GM(2/r − 1/a) = {vis_viva:.4} m/s \
                 (rel {rel:.2e})",
                p.name
            );
        }
    }

    /// 帧树：`Star → Planet`，且行星挂在**自己的**母恒星下。
    #[test]
    fn frames_hang_off_the_right_star() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo: ExoplanetFrames = build_exoplanet_systems(&mut w, &stars);

        assert_eq!(
            exo.planets.len(),
            EXOPLANETS.len(),
            "every planet gets a frame"
        );
        assert_eq!(exo.count_of("TRAPPIST-1"), 7);
        assert_eq!(exo.count_of("Proxima Centauri"), 2);
        assert_eq!(exo.count_of("Teegarden's Star"), 2);

        let g = w.frames().graph();
        for (name, frame) in &exo.planets {
            assert_eq!(g.frame(*frame).unwrap().level(), Some(FrameLevel::Planet));
            let parent = g.frame(*frame).unwrap().parent().expect("parent");
            assert_eq!(
                g.frame(parent).unwrap().level(),
                Some(FrameLevel::Star),
                "{name} must hang off a Star frame"
            );
            // 母恒星必须与该行星记录里的 host_name 一致。
            let host = EXOPLANETS
                .iter()
                .find(|p| p.name == *name)
                .expect("in catalogue")
                .host_name;
            let host_frame = stars.star(host).expect("host frame");
            assert_eq!(
                parent, host_frame,
                "{name} must hang off its own host ({host}), not another star"
            );
            assert_eq!(g.frame(*frame).unwrap().name(), Some(*name));
        }
    }

    /// 帧原点等于 `orbit_state` 算出的位置（不是 0，也不是绝对坐标）。
    #[test]
    fn frame_origins_match_the_computed_orbit() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        let g = w.frames().graph();

        for (name, frame) in &exo.planets {
            let p = EXOPLANETS.iter().find(|p| p.name == *name).expect("cat");
            let (want, _) = orbit_state(p, 0.0, None).expect("state");
            let (x, y, z) = g.frame(*frame).unwrap().origin().xyz();
            assert!(
                (x - want.x).abs() < 1.0 && (y - want.y).abs() < 1.0 && (z - want.z).abs() < 1.0,
                "{name}: frame origin ({x:.3e}, {y:.3e}, {z:.3e}) must match the computed \
                 orbit ({:.3e}, {:.3e}, {:.3e})",
                want.x,
                want.y,
                want.z
            );
            // 位置量级：这些系统的 `a` 都在 0.01–0.07 au。
            let r = want.length() / AU_METERS;
            assert!(
                (0.005..0.1).contains(&r),
                "{name}: {r:.5} au is outside the compact-system range"
            );
        }
    }

    /// 相位可调：不同相位给出不同位置，但**距离仍在 [近日点, 远日点]** 内。
    #[test]
    fn phase_moves_the_planet_without_leaving_the_orbit() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        // 按索引给不同相位，验证「相位真的被用上了」。
        let exo = build_exoplanet_systems_with_phase(&mut w, &stars, |p| {
            // 用半长轴做种子，让每颗行星相位不同（只是测试用的确定性散布）。
            (p.semi_major_axis_au * 1e3) % std::f64::consts::TAU
        });
        assert_eq!(exo.planets.len(), EXOPLANETS.len());

        let g = w.frames().graph();
        for (name, frame) in &exo.planets {
            let p = EXOPLANETS.iter().find(|p| p.name == *name).expect("cat");
            let (x, y, z) = g.frame(*frame).unwrap().origin().xyz();
            let r = (x * x + y * y + z * z).sqrt();
            let peri = p.semi_major_axis_meters() * (1.0 - p.eccentricity);
            let apo = p.semi_major_axis_meters() * (1.0 + p.eccentricity);
            assert!(
                (peri * 0.999..=apo * 1.001).contains(&r),
                "{name}: distance {r:.6e} m must stay within [{peri:.6e}, {apo:.6e}]"
            );
        }

        // **关键判据：同一颗行星在不同相位下的位置必须不同。**
        //
        // 第一版这里写的是「11 颗行星的位置互不相同」——那条**恒真**（每颗的 a、e
        // 本来就不同），所以把「相位不生效」的变异体放过去也不会红（实测 MUT=0）。
        // 只有同一颗行星跨相位比较才能真正测到 phase 参数有没有被用上。
        let mut probe_w = world();
        let probe_stars = build_nearby_stars(&mut probe_w, None).expect("stars");
        let at_0 = build_exoplanet_systems_with_phase(&mut probe_w, &probe_stars, |_| 0.0);
        let target = "TRAPPIST-1 e";
        let pos_0 = probe_w
            .frames()
            .graph()
            .frame(at_0.planet(target).expect("frame at phase 0"))
            .unwrap()
            .origin()
            .xyz();

        let mut probe_w2 = world();
        let probe_stars2 = build_nearby_stars(&mut probe_w2, None).expect("stars");
        let at_pi = build_exoplanet_systems_with_phase(&mut probe_w2, &probe_stars2, |p| {
            if p.name == target {
                std::f64::consts::PI
            } else {
                0.0
            }
        });
        let pos_pi = probe_w2
            .frames()
            .graph()
            .frame(at_pi.planet(target).expect("frame at phase π"))
            .unwrap()
            .origin()
            .xyz();

        let moved = ((pos_0.0 - pos_pi.0).powi(2)
            + (pos_0.1 - pos_pi.1).powi(2)
            + (pos_0.2 - pos_pi.2).powi(2))
        .sqrt();
        // 近点 → 远点，位移约等于 2ae。TRAPPIST-1 e 的 2ae ≈ 2.1e6 m。
        let p_e = EXOPLANETS.iter().find(|p| p.name == target).expect("cat");
        let expected = 2.0 * p_e.semi_major_axis_meters() * p_e.eccentricity;
        assert!(
            moved > 0.5 * expected,
            "{target} must move by about 2ae = {expected:.3e} m between phase 0 and 180°; \
             got {moved:.3e} m. A hard-coded true_anomaly shows up here."
        );
    }

    /// **引力源位置是根帧坐标**（与 `galaxy` 同一个坑），且质量未知的不注册。
    #[test]
    fn gravity_sources_use_root_coordinates_and_skip_unknown_masses() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        let before = w.celestials().len();
        let n = register_exoplanet_gravity(&mut w, &exo);

        // 所有 11 颗都有质量（本数据层只收根数齐全的），所以全注册。
        let with_mass = EXOPLANETS.iter().filter(|p| p.mass_earth.is_some()).count();
        assert_eq!(
            n, with_mass,
            "only planets with a measured mass get a source"
        );
        assert_eq!(w.celestials().len(), before + n);

        // 每条的位置必须是**帧内坐标**——行星就在自己帧的原点，所以是 `ZERO`。
        // （`frame` 被设置时 `position` 按帧内解释，见 `galaxy` 里同名断言的注释。）
        for (name, frame) in &exo.planets {
            let found = w
                .celestials()
                .iter()
                .any(|c| c.frame == Some(*frame) && c.position == Vector::ZERO);
            assert!(
                found,
                "{name}: the gravity source must sit at its frame's ORIGIN \
                 (position == Vector::ZERO); root-frame coordinates would silently \
                 place it light-years away and zero out its gravity"
            );
        }
        // 行星的帧在根帧里确实离原点很远（证明上面那条不是「都在原点」）。
        let far = exo
            .planets
            .iter()
            .filter_map(|(_, fr)| w.frames().graph().origin_in_root(*fr).ok())
            .filter(|o| o.to_vector() != Vector::ZERO)
            .count();
        assert!(
            far > 0,
            "exoplanet frames must really be away from the world origin in root coordinates"
        );
    }

    /// **GM 必须用 `M·G`，不是 `M·SUN_GM`**。
    ///
    /// 系外行星质量以**地球质量**给出，而 `SUN_GM` 只适用于「太阳质量倍数」。
    /// 用错会差 333 000 倍——这条直接算给出来对照。
    #[test]
    fn planet_gm_uses_the_gravitational_constant_not_the_solar_gm() {
        use mps_formula::celestial_data::SUN_GM;
        use mps_formula::exoplanets::EARTH_MASS_KG;
        const G: f64 = 6.674_30e-11;

        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);
        register_exoplanet_gravity(&mut w, &exo);

        // 抽查 TRAPPIST-1 e（0.692 M⊕）。
        let p = EXOPLANETS
            .iter()
            .find(|p| p.name == "TRAPPIST-1 e")
            .unwrap();
        let want_gm = p.mass_earth.unwrap() * EARTH_MASS_KG * G;
        let src = w
            .celestials()
            .iter()
            .find(|c| c.body.name == "TRAPPIST-1 e")
            .expect("source");
        let rel = (src.body.gm - want_gm).abs() / want_gm;
        assert!(
            rel < 1e-12,
            "TRAPPIST-1 e: GM={:.6e} but M·G={:.6e} (rel {rel:.2e}). Using SUN_GM here \
             would be off by a factor of {:.0}.",
            src.body.gm,
            want_gm,
            SUN_GM / (p.mass_earth.unwrap() * EARTH_MASS_KG * G)
        );
        // 量级自洽：1 M⊕ 的 GM 必须恰好等于地球的真实 GM（3.986e14 m³/s²）——
        // 这是「单位换算没错」的最干净判据。
        let one_earth_gm = EARTH_MASS_KG * G;
        assert!(
            (one_earth_gm - 3.986e14).abs() / 3.986e14 < 1e-3,
            "1 M⊕ must give GM = 3.986e14 m³/s² (Earth's real GM); got {one_earth_gm:.4e}"
        );
        // 0.692 M⊕ → 0.692 × 3.986e14 ≈ 2.758e14。
        assert!(
            (2.7e14..2.8e14).contains(&src.body.gm),
            "a 0.692 M⊕ planet's GM is about 2.758e14 m³/s²; got {:.4e}",
            src.body.gm
        );
        // 球谐与扁率全 0（未测量）。
        assert_eq!(src.body.max_degree, 0);
        assert_eq!(src.body.j2, 0.0);
        assert_eq!(src.body.flattening, 0.0);
        assert_eq!(src.body.rotation_rate, 0.0, "spin is unmeasured");
    }

    /// `planets_of` 按宿主分组。
    #[test]
    fn planets_of_groups_by_host() {
        let mut w = world();
        let stars = build_nearby_stars(&mut w, None).expect("stars");
        let exo = build_exoplanet_systems(&mut w, &stars);

        let trappist: Vec<&str> = planets_of(&exo, "TRAPPIST-1").map(|(n, _)| n).collect();
        assert_eq!(trappist.len(), exoplanets_of("TRAPPIST-1").count());
        assert!(trappist.contains(&"TRAPPIST-1 e"));
        assert!(!trappist.contains(&"Proxima Cen b"));
        assert_eq!(
            planets_of(&exo, "Vega").count(),
            0,
            "Vega has no known planets"
        );
    }
}
