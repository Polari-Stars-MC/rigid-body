//! 太阳系**扩展成员**：卫星、矮行星、主要小行星。
//!
//! # 与 `ephemeris::SOLAR_SYSTEM` 的分工
//!
//! - `ephemeris::SOLAR_SYSTEM` 是**绕太阳**的 8 大行星（+ 太阳），带 JPL 轨道根数
//!   与每世纪变化率——那张表能算出「某天在哪」。
//! - 本模块是**绕行星**的卫星、以及**绕太阳但不在那张表里**的矮行星 / 小行星。
//!   它们没有 JPL Table 1 那样的根数（那张表只到 8 大行星），所以这里给的是
//!   **平均轨道**（半长轴 + 周期 + 偏心率 + 倾角）+ **自转轴倾角** + **格点坐标**。
//!
//! 为什么值得分开：行星需要「高精度历表」（误差几十角秒），而卫星/矮行星在
//! 这个仓库的用途是**引力源与场景成员**——它们的 GM、轨道半径、自转轴倾角
//! 比「J2000 那天的精确位置」重要得多。
//!
//! # 数据来源
//!
//! - 卫星轨道与半径：[NASA NSSDCA Planetary Satellite Physical Parameters][jplsat]
//! - 矮行星与小行星：[NASA Planetary Fact Sheet (Dwarf Planets)][nasa]
//! - 自转轴倾角：同两张表；金星/天王星等逆向自转用负周期表达
//!
//! [jplsat]: https://ssd.jpl.nasa.gov/sats/phys_par/
//! [nasa]: https://nssdc.gsfc.nasa.gov/planetary/factsheet/
//!
//! # 精度声明
//!
//! 这些是**平均轨道**：真实轨道有偏心率、倾角、节点进动，甚至共振（Io-Europa-
//! Ganymede 的 Laplace 共振、Titan 的偏心率由 Saturn 的倾角维持）。本模块不建模
//! 那些——用来算「某时刻在某处」会有明显误差，用来做**引力源 / 帧原点 / 自转轴**
//! 足够。
//!
//! 卫星的轨道**不受 JPL Table 1 有效期约束**（那张表只覆盖行星）；但卫星数据本
//! 身也是某一历元的平均量，长期外推同样会漂。

/// 一个**绕着某个父天体转**的成员（卫星 / 矮行星的伴星）。
///
/// 刻意不复用 [`crate::celestial_data::Moon`]：那个类型只有 `gm`/`radius`/
/// `semi_major_axis`/`orbital_period` 四个字段，没有自转轴倾角、偏心率、格点坐标。
/// 加字段会动到已有结构（`celestial_data` 是稳定数据层），所以另开一张。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbiterBody {
    /// 名字。
    pub name: &'static str,
    /// 父天体名字（与 `celestial_data::CelestialBody.name` 或
    /// [`crate::ephemeris::SolarSystemBody::name`] 一致）。
    pub parent_name: &'static str,
    /// 引力常数 `GM`（m³/s²）。
    pub gm: f64,
    /// 平均半径（m）。
    pub radius: f64,
    /// 轨道半长轴（m，从**父天体中心**算）。
    pub semi_major_axis: f64,
    /// 轨道偏心率。
    pub eccentricity: f64,
    /// 轨道周期（s）。**负值表示逆行轨道**（如海卫一 Triton）。
    pub orbital_period: f64,
    /// 轨道倾角（度，相对父行星赤道面）。
    pub orbital_inclination_deg: f64,
    /// **自转轴倾角**（度，相对自身轨道法线）。
    ///
    /// 大多数卫星是**潮汐锁定**的（自转轴几乎与轨道法线重合），所以这里的值接近 0。
    /// 例外：土卫八 Iapetus 有明显的自转轴倾斜（~8°），天王星的卫星因为母星躺着
    /// 转而继承了大倾角——那种情况**不在这里表达**（它是父帧姿态的后果，不是卫星
    /// 自己的属性）。
    pub obliquity_deg: f64,
    /// 恒星自转周期（s，负值 = 逆行）。潮汐锁定 ⇒ 等于轨道周期。
    pub sidereal_rotation_period_s: f64,
    /// 星域格点索引（`(x,y,z)`，单位 = 星域边长 `2^53 m`）。
    ///
    /// 太阳系整体在星域 `(0,0,0)`，所以卫星也全是 `(0,0,0)`。保留字段的理由同
    /// 行星：将来换星系改的是数据，不是给坐标系加偏移。
    pub sector_index: (i128, i128, i128),
    /// 星域边长指数（`2^53 m`）。
    pub sector_edge_exp: u32,
}

impl OrbiterBody {
    /// 自转角速度（rad/s，带符号）。
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// 轨道周期（s）的绝对值。
    pub fn period(&self) -> f64 {
        self.orbital_period.abs()
    }

    /// 是否逆行轨道。
    pub fn retrograde(&self) -> bool {
        self.orbital_period < 0.0
    }

    /// 用圆轨道近似给出轨道的**瞬时速率**（m/s）。只用于量级检查与初始速度。
    pub fn circular_speed(&self) -> Option<f64> {
        if self.semi_major_axis <= 0.0 || self.gm <= 0.0 {
            return None;
        }
        // 用父天体的 GM 才是正确的圆轨速度；这里 gm 是**自身**的，所以调用方
        // 应当用 `circular_speed_around(parent_gm)`。
        None
    }

    /// 绕父天体的圆轨速度（m/s）。`parent_gm` 是父天体的 `GM`。
    pub fn circular_speed_around(&self, parent_gm: f64) -> Option<f64> {
        if self.semi_major_axis <= 0.0 || parent_gm <= 0.0 {
            return None;
        }
        let v = (parent_gm / self.semi_major_axis).sqrt();
        v.is_finite().then_some(v)
    }
}

/// 一个**绕太阳**的天体，但不在 `ephemeris::SOLAR_SYSTEM` 里（矮行星 / 小行星）。
///
/// 这些没有 JPL Table 1 的根数，所以给的是平均轨道六根数（无变化率）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DwarfPlanet {
    /// 名字。
    pub name: &'static str,
    /// 引力常数 `GM`（m³/s²）。
    pub gm: f64,
    /// 平均半径（m）。
    pub radius: f64,
    /// 半长轴（m）。
    pub semi_major_axis: f64,
    /// 偏心率。
    pub eccentricity: f64,
    /// 轨道倾角（度，相对黄道）。
    pub inclination_deg: f64,
    /// 轨道周期（s）。
    pub orbital_period: f64,
    /// **自转轴倾角**（度，相对轨道法线）。
    pub obliquity_deg: f64,
    /// 恒星自转周期（s，负值 = 逆行）。
    pub sidereal_rotation_period_s: f64,
    /// 星域格点索引。
    pub sector_index: (i128, i128, i128),
    /// 星域边长指数。
    pub sector_edge_exp: u32,
}

impl DwarfPlanet {
    /// 自转角速度（rad/s）。
    pub fn rotation_rate(&self) -> f64 {
        if self.sidereal_rotation_period_s == 0.0 || !self.sidereal_rotation_period_s.is_finite() {
            return 0.0;
        }
        core::f64::consts::TAU / self.sidereal_rotation_period_s
    }

    /// 用太阳的 `GM` 给出这条轨道的平均速率（m/s）。
    pub fn mean_speed(&self, sun_gm: f64) -> Option<f64> {
        if self.semi_major_axis <= 0.0 {
            return None;
        }
        // 活力方程的平均值近似：圆轨速度按半长轴算。
        let v = (sun_gm / self.semi_major_axis).sqrt();
        v.is_finite().then_some(v)
    }
}

/// 所有绕父天体的成员（卫星）。
pub const ORBITERS: &[OrbiterBody] = &[
    // ---- 地球 ----
    OrbiterBody {
        name: "Moon",
        parent_name: "Earth",
        gm: 4.902_869e12,
        radius: 1.737_4e6,
        semi_major_axis: 3.844e8,
        eccentricity: 0.054_9,
        orbital_period: 2.360_592e6,
        orbital_inclination_deg: 5.145,
        // 潮汐锁定：自转轴倾角 ~6.68°（相对轨道面），但相对黄道只有 1.54°。
        // 这里给的是**相对轨道法线**的值。
        obliquity_deg: 6.68,
        sidereal_rotation_period_s: 2.360_592e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 火星 ----
    OrbiterBody {
        name: "Phobos",
        parent_name: "Mars",
        gm: 7.087e5,
        radius: 1.126_7e4,
        semi_major_axis: 9.376e6,
        eccentricity: 0.015_1,
        orbital_period: 2.755_4e4,
        orbital_inclination_deg: 1.093,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.755_4e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Deimos",
        parent_name: "Mars",
        gm: 9.615e4,
        radius: 6.2e3,
        semi_major_axis: 2.346_3e7,
        eccentricity: 0.000_2,
        orbital_period: 1.090_75e5,
        orbital_inclination_deg: 1.788,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.090_75e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 木星（伽利略卫星 + 内卫星）----
    OrbiterBody {
        name: "Io",
        parent_name: "Jupiter",
        gm: 5.959_916e12,
        radius: 1.821_6e6,
        semi_major_axis: 4.217_0e8,
        eccentricity: 0.004_1,
        orbital_period: 1.528_53e5,
        orbital_inclination_deg: 0.036,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.528_53e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Europa",
        parent_name: "Jupiter",
        gm: 3.202_739e12,
        radius: 1.560_8e6,
        semi_major_axis: 6.711_0e8,
        eccentricity: 0.009_4,
        orbital_period: 3.068_77e5,
        orbital_inclination_deg: 0.466,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.068_77e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Ganymede",
        parent_name: "Jupiter",
        gm: 9.887_834e12,
        radius: 2.634_1e6,
        semi_major_axis: 1.070_4e9,
        eccentricity: 0.001_3,
        orbital_period: 6.184_153e5,
        orbital_inclination_deg: 0.177,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 6.184_153e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Callisto",
        parent_name: "Jupiter",
        gm: 7.179_289e12,
        radius: 2.410_3e6,
        semi_major_axis: 1.882_7e9,
        eccentricity: 0.007_4,
        orbital_period: 1.441_931e6,
        orbital_inclination_deg: 0.192,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.441_931e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 土星 ----
    OrbiterBody {
        name: "Mimas",
        parent_name: "Saturn",
        gm: 2.502_6e9,
        radius: 1.982e5,
        semi_major_axis: 1.855_39e8,
        eccentricity: 0.019_6,
        orbital_period: 8.145_2e4,
        orbital_inclination_deg: 1.574,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 8.145_2e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Enceladus",
        parent_name: "Saturn",
        gm: 7.202_7e9,
        radius: 2.521e5,
        semi_major_axis: 2.379_48e8,
        eccentricity: 0.004_7,
        orbital_period: 1.188_4e5,
        orbital_inclination_deg: 0.009,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.188_4e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Tethys",
        parent_name: "Saturn",
        gm: 4.120_6e9,
        radius: 5.310e5,
        semi_major_axis: 2.946_19e8,
        eccentricity: 0.000_1,
        orbital_period: 1.631_1e5,
        orbital_inclination_deg: 1.091,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.631_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Dione",
        parent_name: "Saturn",
        gm: 7.310_9e9,
        radius: 5.610e5,
        semi_major_axis: 3.773_96e8,
        eccentricity: 0.002_2,
        orbital_period: 2.373_2e5,
        orbital_inclination_deg: 0.028,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.373_2e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Rhea",
        parent_name: "Saturn",
        gm: 1.539_3e10,
        radius: 7.635e5,
        semi_major_axis: 5.271_08e8,
        eccentricity: 0.001_3,
        orbital_period: 3.903_73e5,
        orbital_inclination_deg: 0.345,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.903_73e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Titan",
        parent_name: "Saturn",
        gm: 8.978_1e12,
        radius: 2.574_7e6,
        semi_major_axis: 1.221_87e9,
        eccentricity: 0.028_8,
        orbital_period: 1.378_1e6,
        orbital_inclination_deg: 0.348,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.378_1e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Iapetus",
        parent_name: "Saturn",
        gm: 1.205_4e11,
        radius: 7.344e5,
        semi_major_axis: 3.560_82e9,
        eccentricity: 0.028_6,
        orbital_period: 6.853_378e6,
        orbital_inclination_deg: 15.47,
        // Iapetus 是**非潮汐锁定**的显著例外之一：自转轴有 ~8° 的倾斜。
        obliquity_deg: 8.0,
        sidereal_rotation_period_s: 6.853_378e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 天王星 ----
    OrbiterBody {
        name: "Miranda",
        parent_name: "Uranus",
        gm: 4.4e10,
        radius: 2.358e5,
        semi_major_axis: 1.293_9e8,
        eccentricity: 0.001_3,
        orbital_period: 1.224_1e5,
        orbital_inclination_deg: 4.338,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.224_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Ariel",
        parent_name: "Uranus",
        gm: 8.35e10,
        radius: 5.789e5,
        semi_major_axis: 1.909_0e8,
        eccentricity: 0.001_2,
        orbital_period: 2.176_1e5,
        orbital_inclination_deg: 0.260,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 2.176_1e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Umbriel",
        parent_name: "Uranus",
        gm: 8.51e10,
        radius: 5.846e5,
        semi_major_axis: 2.660_0e8,
        eccentricity: 0.003_9,
        orbital_period: 3.584_6e5,
        orbital_inclination_deg: 0.128,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 3.584_6e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Titania",
        parent_name: "Uranus",
        gm: 2.37e11,
        radius: 7.884e5,
        semi_major_axis: 4.363_0e8,
        eccentricity: 0.001_1,
        orbital_period: 7.522_5e5,
        orbital_inclination_deg: 0.340,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 7.522_5e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Oberon",
        parent_name: "Uranus",
        gm: 2.03e11,
        radius: 7.614e5,
        semi_major_axis: 5.835_2e8,
        eccentricity: 0.001_4,
        orbital_period: 1.163_224e6,
        orbital_inclination_deg: 0.058,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.163_224e6,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 海王星 ----
    OrbiterBody {
        name: "Triton",
        parent_name: "Neptune",
        gm: 1.427_6e12,
        radius: 1.353_4e6,
        semi_major_axis: 3.547_59e8,
        eccentricity: 0.000_0,
        // **负值 = 逆行**。Triton 是太阳系唯一一颗大型逆行卫星（被捕获的
        // Kuiper 带天体），这也是它潮汐演化与轨道倾角的关键特征。
        orbital_period: -5.076_8e5,
        orbital_inclination_deg: 156.885,
        obliquity_deg: 0.0,
        // 潮汐锁定但逆行 → 自转周期也是负的。
        sidereal_rotation_period_s: -5.076_8e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    OrbiterBody {
        name: "Nereid",
        parent_name: "Neptune",
        gm: 2.06e10,
        radius: 1.70e5,
        semi_major_axis: 5.513_8e9,
        eccentricity: 0.750_7,
        orbital_period: 3.111_576_8e7,
        orbital_inclination_deg: 7.23,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 5.7e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    // ---- 冥王星 ----
    OrbiterBody {
        name: "Charon",
        parent_name: "Pluto",
        gm: 1.058e11,
        radius: 6.06e5,
        semi_major_axis: 1.959_1e7,
        eccentricity: 0.000_2,
        orbital_period: 5.511_0e5,
        orbital_inclination_deg: 0.08,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 5.511_0e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
];

/// 绕太阳的**矮行星与小行星**（不在 `ephemeris::SOLAR_SYSTEM` 里）。
pub const DWARF_PLANETS: &[DwarfPlanet] = &[
    DwarfPlanet {
        name: "Ceres",
        // GM = 62.62890 km³/s²（JPL SBDB）。
        gm: 6.262_890e10,
        radius: 4.697e5,
        semi_major_axis: 4.139_1e11,
        eccentricity: 0.075_8,
        inclination_deg: 10.593,
        orbital_period: 1.452_7e8,
        obliquity_deg: 4.0,
        sidereal_rotation_period_s: 3.266_6e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Pluto",
        gm: 8.71e11,
        radius: 1.188_3e6,
        semi_major_axis: 5.906_4e12,
        eccentricity: 0.248_8,
        inclination_deg: 17.16,
        orbital_period: 7.823_4e9,
        // 119.5° = 几乎倒立（与 Charon 形成双星系统，自转被潮汐锁定）。
        obliquity_deg: 119.5,
        sidereal_rotation_period_s: -5.511_0e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Eris",
        gm: 1.108e12,
        radius: 1.163e6,
        semi_major_axis: 1.018_2e13,
        eccentricity: 0.440_7,
        inclination_deg: 44.04,
        orbital_period: 1.759_2e10,
        obliquity_deg: 78.0,
        sidereal_rotation_period_s: 1.415_5e5,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Makemake",
        gm: 2.069e11,
        radius: 7.15e5,
        semi_major_axis: 6.796_1e12,
        eccentricity: 0.155_0,
        inclination_deg: 29.00,
        orbital_period: 9.702_6e9,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 8.096_4e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Haumea",
        gm: 2.674e11,
        radius: 7.80e5,
        semi_major_axis: 6.457_0e12,
        eccentricity: 0.195_0,
        inclination_deg: 28.21,
        orbital_period: 8.986_6e9,
        obliquity_deg: 0.0,
        sidereal_rotation_period_s: 1.409_3e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
    DwarfPlanet {
        name: "Vesta",
        gm: 1.728_8e10,
        radius: 2.627e5,
        semi_major_axis: 3.533_7e11,
        eccentricity: 0.088_7,
        inclination_deg: 7.14,
        orbital_period: 1.326_0e8,
        obliquity_deg: 29.0,
        sidereal_rotation_period_s: 1.923_9e4,
        sector_index: (0, 0, 0),
        sector_edge_exp: 53,
    },
];

/// 按名字查卫星。
pub fn orbiter_by_name(name: &str) -> Option<&'static OrbiterBody> {
    ORBITERS.iter().find(|b| b.name.eq_ignore_ascii_case(name))
}

/// 查某颗行星的所有卫星。
pub fn orbiters_of(parent: &str) -> impl Iterator<Item = &'static OrbiterBody> + '_ {
    ORBITERS
        .iter()
        .filter(move |b| b.parent_name.eq_ignore_ascii_case(parent))
}

/// 按名字查矮行星 / 小行星。
pub fn dwarf_planet_by_name(name: &str) -> Option<&'static DwarfPlanet> {
    DWARF_PLANETS
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}

/// 编译期钉住表形状（改数据时这里的数字要跟着改，改不动就说明漏了）。
const _: () = {
    // 22 颗卫星 + 6 个矮行星/小行星。数字变了必须是有意的。
    assert!(ORBITERS.len() == 22);
    assert!(DWARF_PLANETS.len() == 6);
};
