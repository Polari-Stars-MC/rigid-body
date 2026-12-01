//! `mps_formula::galaxy_data` 测试 —— 邻近恒星与星域索引的守门。
//!
//! 五组断言：
//!
//! 1. **赤道→银道旋转矩阵正确**（银心必须落在 +x，这是最强的单点校验）；
//! 2. **距离往返**：`galactic_xyz_meters()` 的模必须等于 `distance_ly`；
//! 3. **星域索引由公式算出**且与坐标一致（相减后落在 `[0, edge)`）；
//! 4. **帧内偏移**是有界的小量（证明「帧内小坐标 + 帧间大偏移」这条设计成立）；
//! 5. **物理参数量级**（质量/半径/温度/光度之间自洽）。

mod tests {
    use mps_formula::galaxy_data::{
        LIGHT_YEAR_METERS, NEARBY_STARS, SECTOR_EDGE_EXP, StarSystem, distinct_sectors,
        star_by_name, stars_in_sector,
    };

    fn sector_edge() -> f64 {
        f64::from_bits((1023 + SECTOR_EDGE_EXP as u64) << 52)
    }

    /// **赤道→银道变换必须把银心方向放在 +x**。
    ///
    /// 这条用**生产代码**（`StarSystem::galactic_xyz_meters`）验证一个独立已知事实，
    /// 而不是在测试里再抄一遍矩阵——抄一遍的结果是：把生产矩阵改错，测试里的副本
    /// 不会跟着错，于是测试照样通过（这个坑我先踩了一次）。
    ///
    /// 做法：造一个**位于银心方向**的假恒星（RA=266.405°, Dec=-28.936°，正是
    /// J2000 银心），距离取 1 ly。它的 galactic_xyz 必须几乎只有 +x 分量。
    #[test]
    fn galactic_transform_puts_the_galactic_center_on_plus_x() {
        let gc = StarSystem {
            name: "galactic-center-probe",
            designation: "",
            ra_deg: 266.405_10,
            dec_deg: -28.936_175,
            distance_ly: 1.0,
            spectral_type: "",
            mass_solar: 1.0,
            radius_solar: 1.0,
            luminosity_solar: 1.0,
            effective_temperature_k: 5772.0,
            obliquity_deg: 0.0,
            rotation_period_days: 1.0,
            is_multiple: false,
            known_planets: 0,
            note: "",
        };
        let (x, y, z) = gc.galactic_xyz_meters();
        let d = LIGHT_YEAR_METERS;
        let (nx, ny, nz) = (x / d, y / d, z / d);
        assert!(
            (nx - 1.0).abs() < 0.01,
            "the galactic centre must map to +x; got ({nx:.4}, {ny:.4}, {nz:.4})"
        );
        assert!(ny.abs() < 0.01, "no y component; got {ny:.4}");
        assert!(nz.abs() < 0.01, "no z component; got {nz:.4}");
        // 模长必须是 1（矩阵正交）。
        let n = (nx * nx + ny * ny + nz * nz).sqrt();
        assert!(
            (n - 1.0).abs() < 1e-9,
            "the matrix must be orthonormal; got {n}"
        );

        // 反面校验：银**北**极（RA=192.85948°, Dec=27.12825°）必须落在 +z。
        let ngp = StarSystem {
            ra_deg: 192.859_48,
            dec_deg: 27.128_25,
            ..gc
        };
        let (_, _, z2) = ngp.galactic_xyz_meters();
        let nz2 = z2 / d;
        assert!(
            (nz2 - 1.0).abs() < 0.01,
            "the north galactic pole must map to +z; got {nz2:.4}"
        );
    }

    /// 距离往返：银道坐标的模 == `distance_ly`。
    #[test]
    fn distances_round_trip() {
        for s in NEARBY_STARS {
            let (x, y, z) = s.galactic_xyz_meters();
            let r = (x * x + y * y + z * z).sqrt();
            let want = s.distance_ly * LIGHT_YEAR_METERS;
            assert!(
                (r - want).abs() / want < 1e-9,
                "{}: |galactic_xyz| = {r:.6e} but distance_ly says {want:.6e}",
                s.name
            );
        }
    }

    /// 星域索引必须与坐标自洽：`坐标 − 索引·edge ∈ [0, edge)`。
    #[test]
    fn sector_indices_are_consistent_with_coordinates() {
        let edge = sector_edge();
        for s in NEARBY_STARS {
            let (ix, iy, iz) = s.sector_index().expect("index");
            let (x, y, z) = s.galactic_xyz_meters();
            for (name, coord, idx) in [("x", x, ix), ("y", y, iy), ("z", z, iz)] {
                let rem = coord - idx as f64 * edge;
                assert!(
                    (0.0..edge).contains(&rem),
                    "{}: {name} remainder {rem:.4e} must lie in [0, {edge:.4e}) \
                     (a wrong floor vs trunc would put negatives at -1)",
                    s.name
                );
                // 帧内偏移必须与这个余量一致。
                let off = s.offset_within_sector().expect("offset");
                let got = match name {
                    "x" => off.0,
                    "y" => off.1,
                    _ => off.2,
                };
                assert!(
                    (got - rem).abs() < 1e-6,
                    "{}: offset_within_sector {name} must equal the remainder",
                    s.name
                );
            }
        }
    }

    /// 「帧内小坐标 + 帧间大偏移」这条设计必须成立：帧内偏移 < 一个星域边长。
    #[test]
    fn intra_sector_offsets_are_small() {
        let edge = sector_edge();
        for s in NEARBY_STARS {
            let (ox, oy, oz) = s.offset_within_sector().expect("offset");
            let m = ox.abs().max(oy.abs()).max(oz.abs());
            assert!(
                m < edge,
                "{}: intra-sector offset {m:.4e} m must be smaller than one sector ({edge:.4e} m)",
                s.name
            );
        }
    }

    /// 太阳在原点：`(0,0,0)` 不属于表里任何一颗（表里都是**别的**恒星）。
    #[test]
    fn solar_system_sits_at_the_sector_origin() {
        let origin = (0i128, 0i128, 0i128);
        let at_origin: Vec<&str> = stars_in_sector(origin).map(|s| s.name).collect();
        assert!(
            at_origin.is_empty(),
            "no catalogued star is within 0.95 ly of the Sun; got {at_origin:?}"
        );
        // 最近的比邻星在 4.25 ly = 约 4.5 个星域之外。
        let proxima = star_by_name("Proxima Centauri").expect("Proxima");
        let (ix, iy, iz) = proxima.sector_index().unwrap();
        let chebyshev = ix.abs().max(iy.abs()).max(iz.abs());
        assert!(
            (4..=5).contains(&chebyshev),
            "Proxima at 4.25 ly must be 4-5 sectors away; got {chebyshev}"
        );
    }

    /// 表里必须是**多个**星域，否则「银河系其他星域」这名头站不住。
    #[test]
    fn the_catalogue_spans_many_sectors() {
        let sectors = distinct_sectors();
        assert!(
            sectors.len() >= 20,
            "the catalogue must span many sectors; got {}",
            sectors.len()
        );
        // 每个列出的星域都必须真的能查回至少一颗恒星。
        for idx in &sectors {
            let n = stars_in_sector(*idx).count();
            assert!(n >= 1, "sector {idx:?} must contain at least one star");
        }
        // 总数守恒：所有星域的恒星数之和 == 表长。
        let total: usize = sectors.iter().map(|i| stars_in_sector(*i).count()).sum();
        assert_eq!(total, NEARBY_STARS.len());
    }

    /// 物理参数量级自洽。
    #[test]
    fn stellar_parameters_are_plausible() {
        for s in NEARBY_STARS {
            assert!(
                (0.05..=30.0).contains(&s.mass_solar),
                "{}: mass {} M☉ is implausible",
                s.name,
                s.mass_solar
            );
            assert!(
                (0.1..=60.0).contains(&s.radius_solar),
                "{}: radius {} R☉ is implausible",
                s.name,
                s.radius_solar
            );
            assert!(
                (2000.0..=12_000.0).contains(&s.effective_temperature_k),
                "{}: Teff {} K is outside the stellar range",
                s.name,
                s.effective_temperature_k
            );
            assert!(s.luminosity_solar > 0.0, "{}", s.name);
            assert!(
                (0.0..=360.0).contains(&s.ra_deg),
                "{}: RA must be in [0, 360)",
                s.name
            );
            assert!(
                (-90.0..=90.0).contains(&s.dec_deg),
                "{}: Dec must be in [-90, 90]",
                s.name
            );
            assert!(
                s.distance_ly > 0.0 && s.distance_ly < 100.0,
                "{}: this catalogue is 'nearby'",
                s.name
            );
            // 温度-光度的一致性：用黑体半径关系 L = 4πR²σT⁴ 检验量级。
            //
            // 容差 3 倍（对数意义上的「同数量级」）：M 型矮星的大气模型偏离黑体
            // 很远（分子吸收带），而巨星/亚巨星的「半径」是视直径测量，本就粗糙。
            // 这条能抓住「把半径写成太阳质量」这类量级错误，抓不住 30% 的精度问题——
            // 那不是它的职责。
            let expected =
                s.radius_solar * s.radius_solar * (s.effective_temperature_k / 5772.0).powi(4);
            let rel = (s.luminosity_solar - expected).abs() / s.luminosity_solar.max(expected);
            assert!(
                rel < 0.8,
                "{}: L={} L☉ vs R²·(T/5772K)⁴={expected:.3} — a wrong radius or \
                 temperature shows up here",
                s.name,
                s.luminosity_solar
            );
            assert!(
                s.rotation_rate().is_finite() && s.rotation_rate() > 0.0,
                "{}: rotation rate",
                s.name
            );
        }
    }

    /// 查询入口：名字大小写不敏感、未知名字返回 `None`。
    #[test]
    fn name_lookup() {
        assert_eq!(star_by_name("sirius").map(|s| s.name), Some("Sirius"));
        assert_eq!(star_by_name("VEGA").map(|s| s.name), Some("Vega"));
        assert!(star_by_name("Betelgeuse").is_none());
        // 多星系统标了 `is_multiple`。
        assert!(star_by_name("Sirius").unwrap().is_multiple);
        assert!(!star_by_name("Proxima Centauri").unwrap().is_multiple);
    }

    /// 编译期钉住表形状与常量。
    const _: () = {
        assert!(NEARBY_STARS.len() == 30);
        assert!(SECTOR_EDGE_EXP == 53);
        assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
        const fn assert_copy<T: Copy>() {}
        assert_copy::<StarSystem>();
    };
}
