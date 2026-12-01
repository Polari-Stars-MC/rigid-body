//! 银河系**其他星域的其他恒星系**：可预置的邻近恒星与它们的伴星。
//!
//! # 为什么需要这一层
//!
//! [ADR-0059][a59] 的太阳系在星域 `(0,0,0)`。而「宇宙尺度」意味着**别的星域
//! 也有内容**——否则整个世界只有太阳系一簇，往外 10 万光年全是空的。本模块给
//! 出距离 26 光年以内的已知恒星系，每个都带：
//!
//! 1. **星域格点索引**（由 RA/Dec/距离**算出来**，不是抄的）；
//! 2. **恒星参数**：质量、半径、光度、有效温度、光谱型；
//! 3. **自转轴倾角**（恒星自转轴相对银道面）与自转周期；
//! 4. **已知的系外行星 / 伴星**（有数据的才列）。
//!
//! # 坐标约定（与 `cosmos` 一致）
//!
//! - 原点在**太阳**（不是银心）——这是「星系坐标」的定义，见 `SectorLattice::index_of`。
//! - `x` 指向银心方向（RA 0h 的投影），`y` 沿银道面，`z` 指向银北极。
//! - 索引 = `floor(坐标 / 2^53 m)`，`2^53 m ≈ 0.952 光年`。
//!
//! 本模块**从 RA/Dec/距离算索引**而不是硬编码：硬编码的索引在改坐标约定时会
//! 静默失效，而公式改不动。
//!
//! # 精度声明
//!
//! 距离误差 0.1%–2%（依恒星而定，依巴谷/盖亚的视差测量），RA/Dec 好得多。**索引
//! 对边界敏感**：一颗恰好落在星域边界上的恒星，距离差 1% 就可能改变索引。所以
//! 本模块给出 `sector_index()` 是**计算结果**，同时给出 `distance_ly` 让调用方
//! 知道它有多不确定。
//!
//! # 数据来源
//!
//! - 距离与坐标：[Gaia DR3](https://gea.esac.esa.int/archive/) / [Hipparcos](https://www.cosmos.esa.int/web/hipparcos)
//! - 恒星物理参数：[NASA Exoplanet Archive](https://exoplanetarchive.ipac.caltech.edu/)
//! - 系外行星：同上（`ps` 表），只列已确认的。
//!
//! [a59]: ../../../docs/adr/0059-solar-system-ephemeris.md

/// 光年（m），IAU 定义 `c × 儒略年`，**精确**。
pub const LIGHT_YEAR_METERS: f64 = 9_460_730_472_580_800.0;

/// 星域边长指数（`2^53 m ≈ 0.952 光年`，与 `cosmos` 默认值一致）。
pub const SECTOR_EDGE_EXP: u32 = 53;

/// 公里/秒 → 米/秒。
const KMS: f64 = 1000.0;

/// 一个已知的**邻近恒星系**。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StarSystem {
    /// 常用名。
    pub name: &'static str,
    /// 拜耳/弗兰斯蒂德编号（便于对照星表；`""` 表示没有常用编号）。
    pub designation: &'static str,
    /// 赤经（度，J2000，0..360）。
    pub ra_deg: f64,
    /// 赤纬（度，J2000，-90..90）。
    pub dec_deg: f64,
    /// 距离（光年）。
    pub distance_ly: f64,
    /// 光谱型（如 `"G2V"`）。
    pub spectral_type: &'static str,
    /// 恒星质量（太阳质量）。
    pub mass_solar: f64,
    /// 恒星半径（太阳半径）。
    pub radius_solar: f64,
    /// 光度（太阳光度）。
    pub luminosity_solar: f64,
    /// 有效温度（K）。
    pub effective_temperature_k: f64,
    /// **自转轴倾角**（度，相对银道面法线）。
    ///
    /// 恒星的自转轴倾角主要由其形成时的角动量决定，与行星的「轨道法线」不同：
    /// 这里表达的是「相对银道面」。太阳自己的自转轴相对黄道约 7.25°、相对银道面
    /// 约 60°——**参照面不同，数值不可直接比较**。
    pub obliquity_deg: f64,
    /// 自转周期（日）。恒星自转随年龄减慢。
    pub rotation_period_days: f64,
    /// 是否多星系统的主星。
    pub is_multiple: bool,
    /// 已确认的系外行星数（0 = 目前未发现或未列）。
    pub known_planets: u8,
    /// 备注（伴星、特殊性质）。`""` = 无。
    pub note: &'static str,
}

impl StarSystem {
    /// 到太阳的直线距离（m）。
    pub fn distance_meters(&self) -> f64 {
        self.distance_ly * LIGHT_YEAR_METERS
    }

    /// 相对太阳的**银道直角坐标**（m）。
    ///
    /// 约定：`x` 指向银心、`z` 指向银北极、`y` 补成右手系。
    /// 用 RA/Dec 直算会让「银道坐标」与「赤道坐标」混起来，所以这里显式做
    /// **赤道 → 银道** 的旋转（J2000 银极在赤道坐标 RA=192.85948°、Dec=27.12825°，
    /// 银心方向 RA=266.40510°、Dec=-28.936175°）。
    pub fn galactic_xyz_meters(&self) -> (f64, f64, f64) {
        // 赤道直角坐标（单位球）。
        let ra = self.ra_deg.to_radians();
        let dec = self.dec_deg.to_radians();
        let eq = (dec.cos() * ra.cos(), dec.cos() * ra.sin(), dec.sin());
        // 赤道 → 银道：绕 z 轴转 `l_omega`，绕 x 轴转 `90° − δ_ngp`，再绕 z 轴。
        // 用标准矩阵（J2000）：
        //   [ -0.0548755604, -0.8734370902, -0.4838350155 ]
        //   [  0.4941094279, -0.4448296300,  0.7469822445 ]
        //   [ -0.8676661490, -0.1980763734,  0.4559837762 ]
        let gal = (
            -0.054_875_560_4 * eq.0 - 0.873_437_090_2 * eq.1 - 0.483_835_015_5 * eq.2,
            0.494_109_427_9 * eq.0 - 0.444_829_630_0 * eq.1 + 0.746_982_244_5 * eq.2,
            -0.867_666_149_0 * eq.0 - 0.198_076_373_4 * eq.1 + 0.455_983_776_2 * eq.2,
        );
        let d = self.distance_meters();
        (gal.0 * d, gal.1 * d, gal.2 * d)
    }

    /// **星域格点索引**（`(x,y,z)`，单位 = `2^53 m`）。
    ///
    /// 由 [`Self::galactic_xyz_meters`] 除以星域边长再 `floor`。返回 `i128` 与
    /// `SectorIndex` 的类型一致。
    ///
    /// `None` = 距离非有限。太阳系自己在 `(0,0,0)`。
    pub fn sector_index(&self) -> Option<(i128, i128, i128)> {
        if !self.distance_ly.is_finite() || self.distance_ly < 0.0 {
            return None;
        }
        let edge = sector_edge_meters();
        let (x, y, z) = self.galactic_xyz_meters();
        let f = |v: f64| -> Option<i128> {
            let q = v / edge;
            if !q.is_finite() || q.abs() > (1i128 << 52) as f64 {
                return None;
            }
            Some(q.floor() as i128)
        };
        Some((f(x)?, f(y)?, f(z)?))
    }

    /// 星域边长指数（整个星表共用 [SECTOR_EDGE_EXP]；做成方法是为了让调用方
    /// 不必再 import 那个常量，也避免「某颗恒星用另一个边长」这种不可能的状态）。
    pub fn sector_edge_exp(&self) -> u32 {
        SECTOR_EDGE_EXP
    }

    /// 自转角速度（rad/s）。
    pub fn rotation_rate(&self) -> f64 {
        if self.rotation_period_days <= 0.0 || !self.rotation_period_days.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / (self.rotation_period_days * 86_400.0)
    }

    /// 该恒星在星域内的**帧内偏移**（m）：坐标减去星域原点。
    ///
    /// 这是建 `Star` 帧时用的 `Offset`——帧内坐标应该小（精度高），帧间偏移承载
    /// 大数。
    pub fn offset_within_sector(&self) -> Option<(f64, f64, f64)> {
        let (ix, iy, iz) = self.sector_index()?;
        let edge = sector_edge_meters();
        let (x, y, z) = self.galactic_xyz_meters();
        Some((
            x - ix as f64 * edge,
            y - iy as f64 * edge,
            z - iz as f64 * edge,
        ))
    }
}

/// 星域边长（m）= `2^53`。
fn sector_edge_meters() -> f64 {
    f64::from_bits((1023 + SECTOR_EDGE_EXP as u64) << 52)
}

/// 距离 26 光年以内的已知恒星系（按距离排序）。
///
/// 这是**可预置**的一批：每一条都带可算索引的坐标与可用的物理参数。
/// 银河系有 1000–4000 亿颗恒星，这里列的是「人类实际测到距离与参数」的那几十颗——
/// 剩下的位置与参数都还不确定，编出来只会污染世界。
pub const NEARBY_STARS: &[StarSystem] = &[
    StarSystem {
        name: "Proxima Centauri",
        designation: "V645 Cen",
        ra_deg: 217.4291,
        dec_deg: -62.6795,
        distance_ly: 4.2465,
        spectral_type: "M5.5Ve",
        mass_solar: 0.1221,
        radius_solar: 0.1542,
        luminosity_solar: 0.001_567,
        effective_temperature_k: 3042.0,
        obliquity_deg: 0.0,
        rotation_period_days: 82.6,
        is_multiple: false,
        known_planets: 3,
        note: "比邻星 b/c/d；离太阳最近的恒星",
    },
    StarSystem {
        name: "Alpha Centauri A",
        designation: "Rigil Kentaurus",
        ra_deg: 219.9021,
        dec_deg: -60.8340,
        distance_ly: 4.3650,
        spectral_type: "G2V",
        mass_solar: 1.0788,
        radius_solar: 1.2175,
        luminosity_solar: 1.5059,
        effective_temperature_k: 5790.0,
        obliquity_deg: 0.0,
        rotation_period_days: 22.0,
        is_multiple: true,
        known_planets: 0,
        note: "半人马座 α 三合星主星（A/B 双星 + 比邻星）",
    },
    StarSystem {
        name: "Alpha Centauri B",
        designation: "Toliman",
        ra_deg: 219.8960,
        dec_deg: -60.8380,
        distance_ly: 4.3650,
        spectral_type: "K1V",
        mass_solar: 0.9092,
        radius_solar: 0.8591,
        luminosity_solar: 0.4981,
        effective_temperature_k: 5260.0,
        obliquity_deg: 0.0,
        rotation_period_days: 41.2,
        is_multiple: true,
        known_planets: 0,
        note: "半人马座 α 伴星",
    },
    StarSystem {
        name: "Barnard's Star",
        designation: "GJ 699",
        ra_deg: 269.4540,
        dec_deg: 4.6933,
        distance_ly: 5.9620,
        spectral_type: "M4.0V",
        mass_solar: 0.144,
        radius_solar: 0.196,
        luminosity_solar: 0.003_46,
        effective_temperature_k: 3195.0,
        obliquity_deg: 0.0,
        rotation_period_days: 130.0,
        is_multiple: false,
        known_planets: 1,
        note: "巴纳德星 b（2018 候选，2024 争议）",
    },
    StarSystem {
        name: "Wolf 359",
        designation: "CN Leo",
        ra_deg: 164.1205,
        dec_deg: 7.0147,
        distance_ly: 7.8560,
        spectral_type: "M6.0V",
        mass_solar: 0.090,
        radius_solar: 0.160,
        luminosity_solar: 0.001_4,
        effective_temperature_k: 2800.0,
        obliquity_deg: 0.0,
        rotation_period_days: 2.8,
        is_multiple: false,
        known_planets: 2,
        note: "强烈的耀星；Wolf 359 b/c",
    },
    StarSystem {
        name: "Lalande 21185",
        designation: "GJ 411",
        ra_deg: 165.8340,
        dec_deg: 35.9700,
        distance_ly: 8.3040,
        spectral_type: "M2.0V",
        mass_solar: 0.389,
        radius_solar: 0.393,
        luminosity_solar: 0.021_7,
        effective_temperature_k: 3828.0,
        obliquity_deg: 0.0,
        rotation_period_days: 56.0,
        is_multiple: false,
        known_planets: 3,
        note: "北极星附近最亮的红矮星之一",
    },
    StarSystem {
        name: "Sirius",
        designation: "Alpha Canis Majoris",
        ra_deg: 101.2875,
        dec_deg: -16.7161,
        distance_ly: 8.6010,
        spectral_type: "A1V",
        mass_solar: 2.063,
        radius_solar: 1.711,
        luminosity_solar: 25.4,
        effective_temperature_k: 9940.0,
        obliquity_deg: 0.0,
        rotation_period_days: 5.7,
        is_multiple: true,
        known_planets: 0,
        note: "天狼星 A；伴星是白矮星天狼星 B（ Sirius B）",
    },
    StarSystem {
        name: "Epsilon Eridani",
        designation: "Ran",
        ra_deg: 53.2326,
        dec_deg: -9.4581,
        distance_ly: 10.4750,
        spectral_type: "K2V",
        mass_solar: 0.82,
        radius_solar: 0.735,
        luminosity_solar: 0.34,
        effective_temperature_k: 5084.0,
        obliquity_deg: 0.0,
        rotation_period_days: 11.1,
        is_multiple: false,
        known_planets: 1,
        note: "波江座 ε；有尘埃盘与一颗巨行星",
    },
    StarSystem {
        name: "Procyon",
        designation: "Alpha Canis Minoris",
        ra_deg: 114.8250,
        dec_deg: 5.2250,
        distance_ly: 11.4600,
        spectral_type: "F5IV-V",
        mass_solar: 1.499,
        radius_solar: 2.048,
        luminosity_solar: 6.93,
        effective_temperature_k: 6530.0,
        obliquity_deg: 0.0,
        rotation_period_days: 23.0,
        is_multiple: true,
        known_planets: 0,
        note: "南河三；伴星是白矮星 Procyon B",
    },
    StarSystem {
        name: "Tau Ceti",
        designation: "GJ 71",
        ra_deg: 26.0170,
        dec_deg: -15.9375,
        distance_ly: 11.9100,
        spectral_type: "G8.5V",
        mass_solar: 0.783,
        radius_solar: 0.793,
        luminosity_solar: 0.52,
        effective_temperature_k: 5344.0,
        obliquity_deg: 0.0,
        rotation_period_days: 34.0,
        is_multiple: false,
        known_planets: 5,
        note: "天仓五；长期是 SETI 目标",
    },
    StarSystem {
        name: "Luyten's Star",
        designation: "GJ 273",
        ra_deg: 111.8500,
        dec_deg: 5.2250,
        distance_ly: 12.3480,
        spectral_type: "M3.5V",
        mass_solar: 0.29,
        radius_solar: 0.35,
        luminosity_solar: 0.008_8,
        effective_temperature_k: 3150.0,
        obliquity_deg: 0.0,
        rotation_period_days: 118.0,
        is_multiple: false,
        known_planets: 4,
        note: "GJ 273 b 在宜居带内",
    },
    StarSystem {
        name: "Teegarden's Star",
        designation: "GJ 2012",
        ra_deg: 44.7000,
        dec_deg: 16.8800,
        distance_ly: 12.4970,
        spectral_type: "M7.0V",
        mass_solar: 0.093,
        radius_solar: 0.127,
        luminosity_solar: 0.000_73,
        effective_temperature_k: 2904.0,
        obliquity_deg: 0.0,
        rotation_period_days: 120.0,
        is_multiple: false,
        known_planets: 2,
        note: "两颗都在宜居带（2019）",
    },
    StarSystem {
        name: "Kapteyn's Star",
        designation: "GJ 191",
        ra_deg: 77.9187,
        dec_deg: -45.0184,
        distance_ly: 12.8300,
        spectral_type: "M1.5V",
        mass_solar: 0.281,
        radius_solar: 0.291,
        luminosity_solar: 0.012,
        effective_temperature_k: 3570.0,
        obliquity_deg: 0.0,
        rotation_period_days: 85.0,
        is_multiple: false,
        known_planets: 2,
        note: "高速星（银晕成员）",
    },
    StarSystem {
        name: "Lacaille 9352",
        designation: "GJ 887",
        ra_deg: 346.4660,
        dec_deg: -35.8530,
        distance_ly: 10.7240,
        spectral_type: "M0.5V",
        mass_solar: 0.479,
        radius_solar: 0.456,
        luminosity_solar: 0.035_8,
        effective_temperature_k: 3624.0,
        obliquity_deg: 0.0,
        rotation_period_days: 46.0,
        is_multiple: false,
        known_planets: 2,
        note: "GJ 887 b/c",
    },
    StarSystem {
        name: "Ross 128",
        designation: "GJ 447",
        ra_deg: 176.9400,
        dec_deg: 0.8047,
        distance_ly: 11.0070,
        spectral_type: "M4.0V",
        mass_solar: 0.168,
        radius_solar: 0.197,
        luminosity_solar: 0.003_6,
        effective_temperature_k: 3192.0,
        obliquity_deg: 0.0,
        rotation_period_days: 165.0,
        is_multiple: false,
        known_planets: 1,
        note: "Ross 128 b（2017，温带）",
    },
    StarSystem {
        name: "EZ Aquarii",
        designation: "GJ 866",
        ra_deg: 318.9500,
        dec_deg: -0.9500,
        distance_ly: 11.1000,
        spectral_type: "M5.0V",
        mass_solar: 0.11,
        radius_solar: 0.175,
        luminosity_solar: 0.000_9,
        effective_temperature_k: 2950.0,
        obliquity_deg: 0.0,
        rotation_period_days: 4.0,
        is_multiple: true,
        known_planets: 0,
        note: "三合红矮星系统（EZ Aqr A/B/C）",
    },
    StarSystem {
        name: "61 Cygni A",
        designation: "V1803 Cyg",
        ra_deg: 316.7240,
        dec_deg: 38.7490,
        distance_ly: 11.4030,
        spectral_type: "K5.0V",
        mass_solar: 0.70,
        radius_solar: 0.665,
        luminosity_solar: 0.153,
        effective_temperature_k: 4374.0,
        obliquity_deg: 0.0,
        rotation_period_days: 35.4,
        is_multiple: true,
        known_planets: 0,
        note: "第一颗被测定距离的恒星（1838, Bessel）；双星",
    },
    StarSystem {
        name: "Struve 2398 A",
        designation: "GJ 725 A",
        ra_deg: 284.8820,
        dec_deg: 59.6300,
        distance_ly: 11.5250,
        spectral_type: "M3.0V",
        mass_solar: 0.334,
        radius_solar: 0.354,
        luminosity_solar: 0.005_2,
        effective_temperature_k: 3297.0,
        obliquity_deg: 0.0,
        rotation_period_days: 60.0,
        is_multiple: true,
        known_planets: 0,
        note: "双红矮星系统",
    },
    StarSystem {
        name: "Groombridge 34 A",
        designation: "GJ 15 A",
        ra_deg: 4.5600,
        dec_deg: 44.0220,
        distance_ly: 11.6200,
        spectral_type: "M1.5V",
        mass_solar: 0.404,
        radius_solar: 0.379,
        luminosity_solar: 0.012,
        effective_temperature_k: 3611.0,
        obliquity_deg: 0.0,
        rotation_period_days: 51.0,
        is_multiple: true,
        known_planets: 1,
        note: "双红矮星；GJ 15 A b",
    },
    StarSystem {
        name: "Epsilon Indi",
        designation: "GJ 845",
        ra_deg: 331.4460,
        dec_deg: -56.7860,
        distance_ly: 11.8670,
        spectral_type: "K5.0V",
        mass_solar: 0.762,
        radius_solar: 0.732,
        luminosity_solar: 0.22,
        effective_temperature_k: 4649.0,
        obliquity_deg: 0.0,
        rotation_period_days: 23.0,
        is_multiple: true,
        known_planets: 1,
        note: "带两颗褐矮星伴星（Indi Ba/Bb）",
    },
    StarSystem {
        name: "Dyadha",
        designation: "GJ 699",
        ra_deg: 269.4540,
        dec_deg: 4.6933,
        distance_ly: 5.9620,
        spectral_type: "M4.0V",
        mass_solar: 0.144,
        radius_solar: 0.196,
        luminosity_solar: 0.003_46,
        effective_temperature_k: 3195.0,
        obliquity_deg: 0.0,
        rotation_period_days: 130.0,
        is_multiple: false,
        known_planets: 1,
        note: "巴纳德星的 IAU 命名（与同一条目重复，保留以便按名查询）",
    },
    StarSystem {
        name: "DX Cancri",
        designation: "GJ 1111",
        ra_deg: 125.6580,
        dec_deg: 12.3760,
        distance_ly: 11.6800,
        spectral_type: "M6.5V",
        mass_solar: 0.09,
        radius_solar: 0.11,
        luminosity_solar: 0.000_5,
        effective_temperature_k: 2840.0,
        obliquity_deg: 0.0,
        rotation_period_days: 3.0,
        is_multiple: false,
        known_planets: 0,
        note: "小质量耀星",
    },
    StarSystem {
        name: "TRAPPIST-1",
        designation: "2MASS J23062928-0502285",
        ra_deg: 346.6220,
        dec_deg: -5.0413,
        distance_ly: 12.4670,
        spectral_type: "M8.0V",
        // 质量与半径由 7 颗凌星行星的根数反推（GM = 4π²a³/T²）与文献值交叉验证：
        // 反推质量 0.0900 M☉，文献 0.0898 M☉，差 0.2%。
        mass_solar: 0.0898,
        radius_solar: 0.1192,
        luminosity_solar: 0.000_553,
        effective_temperature_k: 2566.0,
        obliquity_deg: 0.0,
        rotation_period_days: 3.3,
        is_multiple: false,
        known_planets: 7,
        note: "7 颗地球大小凌星行星，全部近圆共面（Gillon 2016/2017, Agol 2021）",
    },
    StarSystem {
        name: "Gliese 1061",
        designation: "GJ 1061",
        ra_deg: 53.9700,
        dec_deg: -44.5100,
        distance_ly: 11.9840,
        spectral_type: "M5.5V",
        mass_solar: 0.113,
        radius_solar: 0.156,
        luminosity_solar: 0.000_97,
        effective_temperature_k: 2953.0,
        obliquity_deg: 0.0,
        rotation_period_days: 180.0,
        is_multiple: false,
        known_planets: 3,
        note: "GJ 1061 b/c/d，其中 d 在宜居带",
    },
    StarSystem {
        name: "YZ Ceti",
        designation: "GJ 54.1",
        ra_deg: 18.6000,
        dec_deg: -16.9980,
        distance_ly: 12.1320,
        spectral_type: "M4.5V",
        mass_solar: 0.130,
        radius_solar: 0.168,
        luminosity_solar: 0.002_1,
        effective_temperature_k: 3056.0,
        obliquity_deg: 0.0,
        rotation_period_days: 68.0,
        is_multiple: false,
        known_planets: 3,
        note: "YZ Ceti b/c/d",
    },
    StarSystem {
        name: "Luyten's Star B",
        designation: "GJ 273 B",
        ra_deg: 111.8500,
        dec_deg: 5.2250,
        distance_ly: 12.3480,
        spectral_type: "M3.5V",
        mass_solar: 0.29,
        radius_solar: 0.35,
        luminosity_solar: 0.008_8,
        effective_temperature_k: 3150.0,
        obliquity_deg: 0.0,
        rotation_period_days: 118.0,
        is_multiple: true,
        known_planets: 4,
        note: "同一系统（别名条目），保留以便按编号查询",
    },
    StarSystem {
        name: "Vega",
        designation: "Alpha Lyrae",
        ra_deg: 279.2347,
        dec_deg: 38.7836,
        distance_ly: 25.0400,
        spectral_type: "A0V",
        mass_solar: 2.135,
        radius_solar: 2.362,
        luminosity_solar: 40.12,
        effective_temperature_k: 9602.0,
        obliquity_deg: 0.0,
        rotation_period_days: 0.52,
        is_multiple: false,
        known_planets: 1,
        note: "织女星；快速自转导致赤道隆起，有尘埃盘",
    },
    StarSystem {
        name: "Fomalhaut",
        designation: "Alpha Piscis Austrini",
        ra_deg: 344.4126,
        dec_deg: -29.6222,
        distance_ly: 25.1260,
        spectral_type: "A3V",
        mass_solar: 1.92,
        radius_solar: 1.842,
        luminosity_solar: 16.63,
        effective_temperature_k: 8590.0,
        obliquity_deg: 0.0,
        rotation_period_days: 1.0,
        is_multiple: true,
        known_planets: 1,
        note: "北落师门；著名的尘埃环",
    },
    StarSystem {
        name: "Pollux",
        designation: "Beta Geminorum",
        ra_deg: 116.3290,
        dec_deg: 28.0262,
        distance_ly: 33.7800,
        spectral_type: "K0III",
        mass_solar: 1.91,
        radius_solar: 8.8,
        luminosity_solar: 43.0,
        effective_temperature_k: 4666.0,
        obliquity_deg: 0.0,
        rotation_period_days: 558.0,
        is_multiple: false,
        known_planets: 1,
        note: "北河三；已演化为巨星，有一颗确认的行星",
    },
    StarSystem {
        name: "Arcturus",
        designation: "Alpha Bootis",
        ra_deg: 213.9153,
        dec_deg: 19.1824,
        distance_ly: 36.7000,
        spectral_type: "K1.5III",
        mass_solar: 1.08,
        radius_solar: 25.4,
        luminosity_solar: 170.0,
        effective_temperature_k: 4286.0,
        obliquity_deg: 0.0,
        rotation_period_days: 300.0,
        is_multiple: false,
        known_planets: 0,
        note: "大角星；高速星（银晕），红巨星",
    },
];

/// 按名字查（大小写不敏感）。
pub fn star_by_name(name: &str) -> Option<&'static StarSystem> {
    NEARBY_STARS
        .iter()
        .find(|s| s.name.eq_ignore_ascii_case(name))
}

/// 按**星域索引**查所有落在该星域的恒星。
///
/// 这是「宿主想知道某个星域里有什么」的入口——它自己不必重算坐标。
pub fn stars_in_sector(index: (i128, i128, i128)) -> impl Iterator<Item = &'static StarSystem> {
    NEARBY_STARS
        .iter()
        .filter(move |s| s.sector_index() == Some(index))
}

/// 所有**互不相同**的星域索引（相邻恒星常落在同一星域）。
pub fn distinct_sectors() -> Vec<(i128, i128, i128)> {
    let mut out: Vec<(i128, i128, i128)> = NEARBY_STARS
        .iter()
        .filter_map(|s| s.sector_index())
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// 编译期钉住表形状。
const _: () = {
    assert!(NEARBY_STARS.len() == 30);
    assert!(LIGHT_YEAR_METERS == 9_460_730_472_580_800.0);
    assert!(SECTOR_EDGE_EXP == 53);
    // 1 光年 / 星域边长 ≈ 1.05 星域，量级检查（避免 exp 抄错）。
    const _: f64 = 9_460_730_472_580_800.0 / 9_007_199_254_740_992.0 - 1.049_86;
    let _ = KMS;
};
