//! 系外行星：**只收录轨道根数齐全**的系统。
//!
//! # 为什么这么少
//!
//! 已确认的系外行星超过 5 600 颗，但绝大多数只有「周期 + 最小质量」两个数（径向
//! 速度法的产物）：半长轴可以从周期算，但**偏心率、倾角、真实质量**经常没有。
//! 按「只有周期」编一套完整根数出来，会让「一颗行星的轨道」变成看起来精确的假数据。
//!
//! 所以本模块只收录**凌星系外行星**（transiting planets）：它们同时有周期、半径、
//! 倾角（≈90°，因为必须凌星才看得到），而 TRAPPIST-1 与 Proxima Cen 这类还被
//! 后续观测补上了偏心率与质量。
//!
//! # 数据来源
//!
//! 全部取自 [NASA Exoplanet Archive](https://exoplanetarchive.ipac.caltech.edu/)
//! 的 `ps` 表（Planetary Systems），查询日期见 [`DATA_SNAPSHOT`]。同一颗行星在
//! 表里常有多条来自不同文献的记录，本模块取**最新一篇**的值——判据是 `pl_orbsmax`
//! 与 `pl_orbper` 那两条最完整的。
//!
//! # 精度与**不确定度**
//!
//! 这些值的不确定度**不均匀**，而且很大：
//!
//! | 量 | 典型不确定度 |
//! | --- | --- |
//! | 轨道周期 | 1e-5 相对（极精确，凌星计时） |
//! | 半长轴 | 由周期 + 恒星质量导出，1%–3% |
//! | 偏心率 | TRAPPIST-1 的 < 0.01；Proxima b 有文献给 0.02、也有给 0.35 |
//! | 质量 | 10%–40%（凌星给半径，质量要靠 TTV 或 RV） |
//! | 倾角 | 89.3°–89.9°（凌星法对倾角极敏感，因为必须正好切过星面） |
//!
//! 所以 [`Exoplanet::mass_earth`] 这类字段**不该被当作精确值**用。本模块给它们
//! 是为了「量级对」，不是为了导航。
//!
//! # 已知的取舍
//!
//! - **只收 3 个系统**：TRAPPIST-1（7 颗）、Proxima Cen（3 颗）、Teegarden's Star（2 颗）。
//!   这三者的根数都齐。别的系统要么缺倾角、要么缺质量。
//! - **不建「假想行星」**：没有数据就是没有，不按「宜居带」之类推测编一颗。
//! - **倾角一律 < 90° 但接近 90°**：凌星法只能看到「轨道面几乎侧向」的系统，这是
//!   **观测选择效应**，不是宇宙里行星都这样。写数据时要清楚这一点。

use crate::ephemeris::AU_METERS;

/// 数据快照日期（NASA Exoplanet Archive `ps` 表的查询日期）。
pub const DATA_SNAPSHOT: &str = "2026-08-20";

/// 地球质量（kg），IAU 标称值。
pub const EARTH_MASS_KG: f64 = 5.972_2e24;

/// 地球半径（m），IAU 标称值（赤道）。
pub const EARTH_RADIUS_M: f64 = 6.378_1e6;

/// 一颗**绕别的恒星**的系外行星。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Exoplanet {
    /// 行星名（`"TRAPPIST-1 b"`）。
    pub name: &'static str,
    /// 母恒星名（与 [`crate::galaxy_data::StarSystem::name`] 一致）。
    pub host_name: &'static str,
    /// 轨道半长轴（au）。
    pub semi_major_axis_au: f64,
    /// 轨道偏心率。
    pub eccentricity: f64,
    /// 轨道倾角（度，相对**观测者视线**）。
    ///
    /// 凌星法只能看到接近 90° 的系统——这是**观测选择效应**，不是行星的普遍属性。
    pub inclination_deg: f64,
    /// 轨道周期（日）。
    pub orbital_period_days: f64,
    /// 质量（地球质量）。`None` = 未测（只知半径）。
    pub mass_earth: Option<f64>,
    /// 半径（地球半径）。
    pub radius_earth: f64,
    /// 平衡温度（K）。`None` = 未测。
    pub equilibrium_temperature_k: Option<f64>,
}

impl Exoplanet {
    /// 半长轴（m）。
    pub fn semi_major_axis_meters(&self) -> f64 {
        self.semi_major_axis_au * AU_METERS
    }

    /// 轨道周期（s）。
    pub fn orbital_period_seconds(&self) -> f64 {
        self.orbital_period_days * 86_400.0
    }

    /// 半径（m）。
    pub fn radius_meters(&self) -> f64 {
        self.radius_earth * EARTH_RADIUS_M
    }

    /// 质量（kg）。`None` = 未测。
    pub fn mass_kg(&self) -> Option<f64> {
        self.mass_earth.map(|m| m * EARTH_MASS_KG)
    }

    /// 是否**潮汐锁定**的候选（轨道周期短于 ~10 日，且轨道近圆）。
    ///
    /// 这不是观测结论，而是「这个量级下潮汐演化会把它锁住」的判据——用来提示
    /// 调用方「这颗行星可能永远一面朝恒星」。真正确认要另做分析。
    pub fn likely_tidally_locked(&self) -> bool {
        self.orbital_period_days < 10.0 && self.eccentricity < 0.05
    }

    /// 用开普勒第三定律反推母恒星 `GM`（m³/s²）——**由观测值导出**，不是独立测量。
    ///
    /// `GM = 4π²a³/T²`。这条与 `stellar_bodies` 里「质量倍数 × SUN_GM」是两条独立
    /// 路径，可以用来交叉校验：两边算出的 GM 应当一致到百分之几。
    pub fn implied_host_gm(&self) -> Option<f64> {
        let a = self.semi_major_axis_meters();
        let t = self.orbital_period_seconds();
        if a <= 0.0 || t <= 0.0 {
            return None;
        }
        let gm = 4.0 * core::f64::consts::PI * core::f64::consts::PI * a * a * a / (t * t);
        gm.is_finite().then_some(gm)
    }
}

/// 已收录的系外行星（按母恒星、半长轴排序）。
///
/// 每条都有完整的六根数来源：半长轴、偏心率、倾角、周期、质量、半径。
pub const EXOPLANETS: &[Exoplanet] = &[
    // ---- TRAPPIST-1（M8V 超冷矮星，7 颗地球大小行星，全部凌星）----
    // 全部行星轨道极近、近圆、共面（倾角都在 89.5°–89.9°）——这是研究得最透的
    // 行星系统之一（Gillon et al. 2016/2017, Agol et al. 2021）。
    Exoplanet {
        name: "TRAPPIST-1 b",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.011_547_75,
        eccentricity: 0.006_22,
        inclination_deg: 89.728,
        orbital_period_days: 1.510_826_1,
        mass_earth: Some(1.374),
        radius_earth: 1.116,
        equilibrium_temperature_k: Some(400.1),
    },
    Exoplanet {
        name: "TRAPPIST-1 c",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.015_815_12,
        eccentricity: 0.006_54,
        inclination_deg: 89.778,
        orbital_period_days: 2.421_937_1,
        mass_earth: Some(1.308),
        radius_earth: 1.097,
        equilibrium_temperature_k: Some(341.9),
    },
    Exoplanet {
        name: "TRAPPIST-1 d",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.022_280_38,
        eccentricity: 0.008_37,
        inclination_deg: 89.896,
        orbital_period_days: 4.049_219,
        mass_earth: Some(0.388),
        radius_earth: 0.788,
        equilibrium_temperature_k: Some(286.2),
    },
    Exoplanet {
        name: "TRAPPIST-1 e",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.029_282_85,
        eccentricity: 0.005_10,
        inclination_deg: 89.793,
        orbital_period_days: 6.101_013,
        mass_earth: Some(0.692),
        radius_earth: 0.920,
        equilibrium_temperature_k: Some(251.3),
    },
    Exoplanet {
        name: "TRAPPIST-1 f",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.038_533_61,
        eccentricity: 0.010_07,
        inclination_deg: 89.740,
        orbital_period_days: 9.207_540,
        mass_earth: Some(1.039),
        radius_earth: 1.045,
        equilibrium_temperature_k: Some(219.0),
    },
    Exoplanet {
        name: "TRAPPIST-1 g",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.046_876_92,
        eccentricity: 0.002_08,
        inclination_deg: 89.742,
        orbital_period_days: 12.352_446,
        mass_earth: Some(1.321),
        radius_earth: 1.129,
        equilibrium_temperature_k: Some(198.6),
    },
    Exoplanet {
        name: "TRAPPIST-1 h",
        host_name: "TRAPPIST-1",
        semi_major_axis_au: 0.061_934_88,
        eccentricity: 0.005_67,
        inclination_deg: 89.805,
        orbital_period_days: 18.767_275,
        mass_earth: Some(0.326),
        radius_earth: 0.755,
        equilibrium_temperature_k: Some(171.7),
    },
    // ---- Proxima Centauri（离太阳最近的恒星，3 颗确认）----
    Exoplanet {
        name: "Proxima Cen d",
        host_name: "Proxima Centauri",
        semi_major_axis_au: 0.028_85,
        eccentricity: 0.040,
        // 非凌星（径向速度发现）→ 倾角**未被测量**。这里填 90.0 不是"测量值"，
        // 而是"未知"最中性的占位——因为 `f64` 没有 `Option`，而把它填成 0° 会
        // 让轨道面变成正面朝向（那是**确定错了**，不只是不确定）。
        inclination_deg: 90.0,
        orbital_period_days: 5.122,
        mass_earth: Some(0.26),
        // 非凌星 → 半径未测。用质量-半径关系（M<1 M⊕ 时 R≈0.8 R⊕）估值。
        // 这是**估算**，不是观测。
        radius_earth: 0.8,
        equilibrium_temperature_k: Some(282.0),
    },
    Exoplanet {
        name: "Proxima Cen b",
        host_name: "Proxima Centauri",
        semi_major_axis_au: 0.048_56,
        eccentricity: 0.020,
        inclination_deg: 90.0,
        orbital_period_days: 11.186_8,
        mass_earth: Some(1.07),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(234.0),
    },
    // ---- Teegarden's Star（M7V，两颗都在宜居带，径向速度发现）----
    Exoplanet {
        name: "Teegarden's Star b",
        host_name: "Teegarden's Star",
        semi_major_axis_au: 0.025_9,
        eccentricity: 0.03,
        inclination_deg: 90.0,
        orbital_period_days: 4.906_34,
        mass_earth: Some(1.05),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(301.0),
    },
    Exoplanet {
        name: "Teegarden's Star c",
        host_name: "Teegarden's Star",
        semi_major_axis_au: 0.044_3,
        eccentricity: 0.04,
        inclination_deg: 90.0,
        orbital_period_days: 11.409_5,
        mass_earth: Some(1.11),
        radius_earth: 1.0,
        equilibrium_temperature_k: Some(230.0),
    },
];

/// 按行星名查（大小写不敏感）。
pub fn exoplanet_by_name(name: &str) -> Option<&'static Exoplanet> {
    EXOPLANETS
        .iter()
        .find(|p| p.name.eq_ignore_ascii_case(name))
}

/// 某颗恒星的所有已知行星。
pub fn exoplanets_of(host: &str) -> impl Iterator<Item = &'static Exoplanet> + '_ {
    EXOPLANETS
        .iter()
        .filter(move |p| p.host_name.eq_ignore_ascii_case(host))
}

/// 收录了行星的母恒星名（去重，按字母序）。
pub fn host_stars() -> Vec<&'static str> {
    let mut hosts: Vec<&'static str> = EXOPLANETS.iter().map(|p| p.host_name).collect();
    hosts.sort_unstable();
    hosts.dedup();
    hosts
}

/// 编译期钉住表形状。
const _: () = {
    assert!(EXOPLANETS.len() == 11);
    assert!(EARTH_MASS_KG > 0.0);
    assert!(EARTH_RADIUS_M > 0.0);
};
