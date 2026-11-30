//! 太阳系的**预置星历**：J2000 轨道根数、自转轴倾角、以及在宇宙域格点里的坐标。
//!
//! # 为什么需要这一层
//!
//! `celestial_data` 给的是**天体本身的常数**（GM、半径、J 带谐、大气）。要让一个
//! 世界真的能跑起来，还缺三样「天体在哪、朝哪、属于哪个域」的数据：
//!
//! 1. **轨道根数 + 变化率**（JPL 的近似历表）：没有它就只能把行星摆在原点，
//!    或者手填一堆坐标——两种都会让「太阳系」变成一个形状不对的东西。
//! 2. **自转轴倾角**（obliquity）：没有它，地球的黄赤交角是 0，季节消失、太阳
//!    同步轨道的进动率算错；天王星是「躺着转」的，倾成 0 会让它的 J2 力矩方向
//!    完全错。
//! 3. **宇宙域 / 星域格点坐标**：本仓库的坐标是分层的（[ADR-0056]），一颗行星
//!    的「绝对位置」是（域索引, 星域索引, 帧内坐标）三元组。不给预置值，宿主
//!    就得自己拿大整数算一遍——那是每个宿主都会算错一遍的东西。
//!
//! # 数据来源（都是公开表，不手编）
//!
//! - 轨道根数与每世纪变化率：[JPL SSD, Approximate Positions of the Planets][jpl1]
//!   Table 1（相对 J2000 平黄道与春分点，标称有效区间 1800–2050 AD）。
//! - 自转轴倾角 / 自转周期 / 赤道半径 / 质量：[NASA NSSDCA Planetary Fact Sheet][nasa]。
//! - 天文单位：IAU 2012 定义值 `1 au = 149 597 870 700 m`（精确）。
//! - 光年：IAU 定义 `1 ly = 9 460 730 472 580 800 m`（精确，`c × 儒略年`）。
//!
//! [jpl1]: https://ssd.jpl.nasa.gov/planets/approx_pos.html
//! [nasa]: https://nssdc.gsfc.nasa.gov/planetary/factsheet/
//! [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
//!
//! # 精度与**有效期**（不要假装它更准）
//!
//! Table 1 的标称误差（1800–2050 AD，日心黄经）：
//!
//! | 天体 | 黄经 | 黄纬 | 距离 |
//! | --- | --- | --- | --- |
//! | 水星 | 15″ | 1″ | 1 000 km |
//! | 金星 | 20″ | 1″ | 4 000 km |
//! | 地月质心 | 20″ | 8″ | 6 000 km |
//! | 火星 | 40″ | 2″ | 25 000 km |
//! | 木星 | 400″ | 10″ | 600 000 km |
//! | 土星 | 600″ | 25″ | 1 500 000 km |
//! | 天王星 | 50″ | 2″ | 1 000 000 km |
//! | 海王星 | 10″ | 1″ | 200 000 km |
//!
//! 也就是说木星的位置有 ~600 000 km 的不确定度，是木星半径的 8 倍。对「轨道力学
//! 演示 / 游戏 / 任务规划的量级估算」足够；对**深空导航**不够，那里要用真正的
//! 数值历表（DE440 之类）。
//!
//! **这张表在 1800–2050 AD 之外不该用**：公式是拟合出来的，外推会单调变坏。
//! [`SolarSystemBody::state_at`] 不会阻止你算 3000 年，但 [`EPHEMERIS_VALID`]
//! 给了可判定的区间，宿主应当用它做门槛。
//!
//! # 与 `celestial_data` 的分工
//!
//! 这里**不重复** GM / 半径 / J2。要拿完整天体常数，用
//! [`crate::celestial_data::get_celestial_body`]，本模块的
//! [`SolarSystemBody::celestial_id`] 给出对应的 `CelestialBodyId`。
//! 这样「GM 只有一个来源」，不会出现两个表对不上的经典事故。

use crate::celestial_data::CelestialBodyId;
use crate::ffi::types::physics::{OrbitalElements, StateVector};
use crate::spaceflight::kepler::elements_to_state;

/// 天文单位（m），IAU 2012 定义值，**精确**。
pub const AU_METERS: f64 = 149_597_870_700.0;

/// 光年（m），IAU 定义 `c × 儒略年`，**精确**。
pub const LIGHT_YEAR_METERS: f64 = 9_460_730_472_580_800.0;

/// J2000.0 历元的儒略日（2000-01-01 12:00 TT）。轨道根数的参考时刻。
pub const J2000_JULIAN_DAY: f64 = 2_451_545.0;

/// 儒略世纪的天数（`36525`）。变化率的单位是「每儒略世纪」。
pub const DAYS_PER_JULIAN_CENTURY: f64 = 36_525.0;

/// 秒 / 日。
pub const SECONDS_PER_DAY: f64 = 86_400.0;

/// 这张近似历表**标称有效**的区间（儒略日）。
///
/// 外推不会报错，只会越来越不准。宿主应当用它做门槛，而不是假设永远准。
pub const EPHEMERIS_VALID: (f64, f64) = (2_378_114.5, 2_469_807.5); // 1800-01-01 … 2050-01-01

/// 一颗行星（或太阳）的预置星历。
///
/// 六个根数各配一个「每儒略世纪」的变化率——JPL Table 1 就是按这个形式给的，
/// 直接照抄比先拟合成别的形式更不容易引入抄写错误。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolarSystemBody {
    /// 对应的天体常数 id（GM/半径/J 带谐从 `celestial_data` 取，不在这里重复）。
    pub celestial_id: CelestialBodyId,
    /// 名字（与 `celestial_data` 里的一致，便于日志/调试）。
    pub name: &'static str,

    // ---- J2000 时刻的六个根数 ----
    /// 半长轴（au）。
    pub semi_major_axis_au: f64,
    /// 偏心率。
    pub eccentricity: f64,
    /// 轨道倾角（度，相对 J2000 平黄道）。
    pub inclination_deg: f64,
    /// 平黄经 `L`（度）。
    pub mean_longitude_deg: f64,
    /// 近日点黄经 `ϖ`（度）。
    pub longitude_of_perihelion_deg: f64,
    /// 升交点黄经 `Ω`（度）。
    pub longitude_of_ascending_node_deg: f64,

    // ---- 每儒略世纪的变化率 ----
    /// 半长轴变化率（au/世纪）。
    pub semi_major_axis_rate: f64,
    /// 偏心率变化率（/世纪）。
    pub eccentricity_rate: f64,
    /// 倾角变化率（度/世纪）。
    pub inclination_rate: f64,
    /// 平黄经变化率（度/世纪）。
    pub mean_longitude_rate: f64,
    /// 近日点黄经变化率（度/世纪）。
    pub longitude_of_perihelion_rate: f64,
    /// 升交点黄经变化率（度/世纪）。
    pub longitude_of_ascending_node_rate: f64,

    // ---- 自转 ----
    /// **自转轴倾角**（度）：自转轴相对轨道法线的夹角。
    ///
    /// 也就是教科书里的 obliquity to orbit。地球 23.44° 给出黄赤交角与季节；
    /// 金星 177.4° 表示它**逆向**自转；天王星 97.8° 表示它几乎躺着转。
    ///
    /// 别把它和轨道倾角（`inclination_deg`）搞混：后者是轨道面相对黄道的夹角，
    /// 前者是自转轴相对轨道面的夹角。两者独立，混用会让一整套力矩算错。
    pub obliquity_deg: f64,
    /// 恒星自转周期（秒）。**负值表示逆向自转**（金星、天王星）。
    pub sidereal_rotation_period_s: f64,

    // ---- 在宇宙域格点里的位置 ----
    /// 宇宙域格点索引（`(x, y, z)`，单位 = 域边长 `2^80 m`）。
    ///
    /// 太阳系整体落在域 `(0, 0, 0)` 里：域边长 `2^80 m ≈ 1.28 亿光年`，
    /// 而银河系直径才 ~10 万光年。所以这个字段现在**全是 0**——但它不是装饰：
    /// 域是 `BigInt` 索引，将来把场景挪到「另一个星系」时改的是这里的值，
    /// 而不是给坐标系加偏移。
    pub domain_index: (i128, i128, i128),
    /// 星域格点索引（`(x, y, z)`，单位 = 星域边长 `2^53 m ≈ 0.95 光年`）。
    ///
    /// 太阳系直径（到日球层顶 ~120 au ≈ 1.8e13 m）远小于一个星域，所以也全是 0。
    /// 取 `i128` 是因为 `SectorIndex` 用 `i128`（[ADR-0055]）。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    pub sector_index: (i128, i128, i128),
    /// 宇宙域边长指数（`edge = 2^80 m`，与 `cosmos` 的默认值一致）。
    pub domain_edge_exp: u32,
    /// 星域边长指数（`edge = 2^53 m`，与 `cosmos` 的默认值一致）。
    pub sector_edge_exp: u32,
}

impl SolarSystemBody {
    /// 该天体在 J2000 之后 `days` 天的**轨道根数**（按 JPL Table 1 线性外推）。
    ///
    /// 返回的 `OrbitalElements` 是 `spaceflight::kepler` 的输入形状，可直接喂给
    /// [`elements_to_state`] 换成位置速度。
    ///
    /// 注意 `OrbitalElements` 用的是**真近点角**，而 JPL 给的是**平黄经**。换算：
    /// `ω = ϖ − Ω`、`M = L − ϖ`，再把 `M` 解 Kepler 方程得偏近点角 `E`，
    /// 最后 `tan(ν/2) = √((1+e)/(1−e)) · tan(E/2)`。
    pub fn elements_at(&self, days_since_j2000: f64) -> Option<OrbitalElements> {
        if !days_since_j2000.is_finite() {
            return None;
        }
        let t = days_since_j2000 / DAYS_PER_JULIAN_CENTURY;

        let a = self.semi_major_axis_au + self.semi_major_axis_rate * t;
        let e = self.eccentricity + self.eccentricity_rate * t;
        let incl = (self.inclination_deg + self.inclination_rate * t).to_radians();
        let l = self.mean_longitude_deg + self.mean_longitude_rate * t;
        let peri = self.longitude_of_perihelion_deg + self.longitude_of_perihelion_rate * t;
        let node = self.longitude_of_ascending_node_deg + self.longitude_of_ascending_node_rate * t;

        // ω = ϖ − Ω
        let argp_deg = peri - node;
        // M = L − ϖ，归到 (−180, 180]
        let mean_anomaly_deg = normalize_degrees(l - peri);

        let m = mean_anomaly_deg.to_radians();
        let ecc_anomaly = solve_kepler(m, e);
        // 真近点角
        let nu = 2.0 * (((1.0 + e) / (1.0 - e)).sqrt() * (ecc_anomaly / 2.0).tan()).atan2(1.0);

        let a_m = a * AU_METERS;
        if !a_m.is_finite()
            || a_m <= 0.0
            || !e.is_finite()
            || e < 0.0
            || e >= 1.0
            || !nu.is_finite()
        {
            return None;
        }

        Some(OrbitalElements {
            semi_major_axis: a_m,
            eccentricity: e,
            inclination: incl,
            raan: node.to_radians(),
            argument_of_periapsis: argp_deg.to_radians(),
            true_anomaly: nu,
        })
    }

    /// 该天体在 J2000 之后 `days` 天的**日心状态矢量**（相对太阳，J2000 平黄道）。
    ///
    /// `mu` 是中心天体的引力常数；对行星绕太阳取 `celestial_data` 里太阳的 `gm`。
    /// 返回 `None` 表示参数不合法（根数退化 / Kepler 不收敛）。
    pub fn state_at(&self, days_since_j2000: f64, mu: f64) -> Option<StateVector> {
        elements_to_state(self.elements_at(days_since_j2000)?, mu)
    }

    /// 自转角速度（rad/s，**带符号**，负 = 逆向）。
    ///
    /// 从恒星自转周期算，`2π / T`。倾角是 [`Self::obliquity_deg`]，两者一起才能
    /// 定出「自转轴朝哪」。
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        std::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// 宇宙域格点里的**绝对**位置下界（m）：把域索引与星域索引折成米。
    ///
    /// 这是「太阳系在宇宙里的门牌号」，不是行星位置。行星位置由
    /// [`Self::state_at`] 给，两者相加才是绝对坐标。
    pub fn lattice_origin_meters(&self) -> Option<(f64, f64, f64)> {
        let domain_edge = edge_from_exp(self.domain_edge_exp)?;
        let sector_edge = edge_from_exp(self.sector_edge_exp)?;
        let fold = |d: i128, s: i128| -> Option<f64> {
            let d = d as f64;
            let s = s as f64;
            let v = d * domain_edge + s * sector_edge;
            v.is_finite().then_some(v)
        };
        Some((
            fold(self.domain_index.0, self.sector_index.0)?,
            fold(self.domain_index.1, self.sector_index.1)?,
            fold(self.domain_index.2, self.sector_index.2)?,
        ))
    }
}

/// `2^exp`（exp > 1023 时 `2^k` 溢出成 `inf`，返回 `None` 而不是悄悄给个 `inf`）。
fn edge_from_exp(exp: u32) -> Option<f64> {
    if exp > 1023 {
        return None;
    }
    Some(f64::from_bits((1023 + exp as u64) << 52))
}

/// 把角度归一到 `(−180, 180]`。
fn normalize_degrees(d: f64) -> f64 {
    let mut v = d % 360.0;
    if v > 180.0 {
        v -= 360.0;
    } else if v <= -180.0 {
        v += 360.0;
    }
    v
}

/// 解 Kepler 方程 `M = E − e·sin E`（弧度制），Newton 迭代。
///
/// 初值取 `E₀ = M + e·sin M`（JPL 文档推荐的更快收敛形式）。迭代上限 60 次，
/// 收敛判据 `|ΔE| ≤ 1e-13`——对 `e < 0.97` 的太阳系行星（最大是水星 0.206）
/// 通常 3–4 次就够。不收敛时返回当前值而不是 panic：Kepler 方程对 `e < 1`
/// 永远有唯一解，不收敛只可能是输入退化（已在上游挡掉）。
fn solve_kepler(m: f64, e: f64) -> f64 {
    let mut ecc = m + e * m.sin();
    for _ in 0..60 {
        let f = ecc - e * ecc.sin() - m;
        let df = 1.0 - e * ecc.cos();
        if df.abs() < 1e-300 {
            break;
        }
        let step = f / df;
        ecc -= step;
        if step.abs() <= 1e-13 {
            break;
        }
    }
    ecc
}

include!("solar_system_data.rs");

/// 太阳系预置表（9 条：太阳 + 8 大行星）。
///
/// 太阳的轨道根数是全 0（它就在日心原点），保留一条记录是为了让
/// 「遍历所有天体」这件事不必特判。
pub const SOLAR_SYSTEM: [SolarSystemBody; 9] = [
    SUN, MERCURY, VENUS, EARTH, MARS, JUPITER, SATURN, URANUS, NEPTUNE,
];

/// 按 `CelestialBodyId` 查预置星历。
pub fn solar_system_body(id: CelestialBodyId) -> Option<&'static SolarSystemBody> {
    SOLAR_SYSTEM.iter().find(|b| b.celestial_id == id)
}

/// 按名字查（大小写不敏感，接受 `"Earth"` / `"earth"`）。
pub fn solar_system_by_name(name: &str) -> Option<&'static SolarSystemBody> {
    SOLAR_SYSTEM
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}
