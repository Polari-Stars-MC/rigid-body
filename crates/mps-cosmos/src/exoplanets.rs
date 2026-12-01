//! 用预置系外行星数据**在恒星系里建出行星帧**。
//!
//! # 为什么需要这一层
//!
//! `mps_formula::exoplanets` 是纯数据（11 颗、3 个系统）。要让它们成为世界里的
//! 东西，得建 `Planet` 帧。与 `galaxy.rs` 同一分工：数据在 `mps-formula`，帧在
//! `mps-cosmos`。
//!
//! # 文档里必须分清的三种量
//!
//! 建帧要一个三维位置，而观测只给了三个根数。所以这里**必须**把「测到的」与
//! 「约定的」分开写清楚，否则一个约定会变成别人以为的测量值：
//!
//! | 量 | 状态 | 来源 |
//! | --- | --- | --- |
//! | 半长轴 `a` | **测量** | 凌星周期 + 恒星质量（`4π²a³/T²` 反解） |
//! | 偏心率 `e` | **测量**（凌星系统）/ 估计（RV 系统） | 凌星计时 / RV 拟合 |
//! | 倾角 `i` | **测量**——但相对**视线**，不是相对某个参考面 | 凌星深度与时长 |
//! | 升交点黄经 `Ω` | **未测量** | 凌星法对 `Ω` 不敏感（对称性） |
//! | 近点幅角 `ω` | **未测量** | 同上 |
//! | 真近点角 `ν` | **未测量** | 需要历元与相位，本数据层没有 |
//!
//! 所以 [`orbit_state`] 里 `Ω`、`ω`、`ν` 一律取 **0**，这是**约定**而不是数据。
//!
//! # 这个约定意味着什么（以及不意味着什么）
//!
//! 取 `Ω = ω = ν = 0` 的效果是：
//!
//! - **对的**：每颗行星到恒星的距离 `a(1−e)`（近点）——这是公式算出来的，不是编的；
//! - **对的**：轨道面相对视线的倾角——那是测量值；
//! - **约定的**：轨道面绕视线的**方位**（`Ω`），以及行星在轨道上的**位置**（`ν`）。
//!
//! 后果：所有行星都从**近点**出发，而且绕视线的方位相同——它们在帧树里会呈现
//! 「同一侧朝内」的排列。这不是物理事实，是「没有相位数据」的直接后果。
//! 需要不同相位时用 [`build_exoplanet_systems_with_phase`] 自己给。
//!
//! # 不做什么
//!
//! - **不建卫星**：系外行星的卫星目前一颗都没确认。
//! - **不建大气/气候**：`equilibrium_temperature_k` 是平衡温度，不是表面温度。
//! - **不把 `mass_earth: None` 当成 0**：质量未知的行星**不注册引力源**
//!   （注册一个质量为 0 的源等于没有，而注册一个猜测值会静默改变动力学）。

use crate::frames::{FrameId, FrameLevel};
use crate::offset::Offset;
use crate::world::CosmosWorld;
use mps_formula::exoplanets::{EXOPLANETS, Exoplanet, exoplanets_of};
use mps_formula::ffi::OrbitalElements;
use mps_formula::spaceflight::kepler::elements_to_state;
use rapier3d::prelude::Vector;
use std::collections::BTreeMap;

/// 建好的系外行星帧。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExoplanetFrames {
    /// 行星名 → `Planet` 帧。
    pub planets: Vec<(&'static str, FrameId)>,
    /// 母恒星名 → 它的行星数（便于校验「都建上了」）。
    pub per_host: BTreeMap<&'static str, usize>,
}

impl ExoplanetFrames {
    /// 按行星名取帧。
    pub fn planet(&self, name: &str) -> Option<FrameId> {
        self.planets
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, f)| *f)
    }

    /// 某颗恒星的行星数。
    pub fn count_of(&self, host: &str) -> usize {
        self.per_host
            .iter()
            .find(|(h, _)| h.eq_ignore_ascii_case(host))
            .map_or(0, |(_, n)| *n)
    }
}

/// 一颗系外行星在某相位上的**恒星中心状态矢量**（m, m/s）。
///
/// `phase_rad` 是真近点角（弧度）。`Ω`、`ω` 恒为 0——见模块文档的「三种量」。
///
/// `host_gm` 用母恒星的 `GM`；传 `None` 时用行星根数反推的值（[`Exoplanet::implied_host_gm`]），
/// 那样速度会与距离自洽，但**不是**独立测量。
pub fn orbit_state(
    planet: &Exoplanet,
    phase_rad: f64,
    host_gm: Option<f64>,
) -> Option<(Vector, Vector)> {
    let mu = host_gm.or_else(|| planet.implied_host_gm())?;
    let elements = OrbitalElements {
        semi_major_axis: planet.semi_major_axis_meters(),
        eccentricity: planet.eccentricity,
        inclination: planet.inclination_deg.to_radians(),
        // **约定**：未测量，取 0。
        raan: 0.0,
        argument_of_periapsis: 0.0,
        true_anomaly: phase_rad,
    };
    let st = elements_to_state(elements, mu)?;
    Some((
        Vector::new(st.position.x, st.position.y, st.position.z),
        Vector::new(st.velocity.x, st.velocity.y, st.velocity.z),
    ))
}

/// 把整个系外行星表建进 `world`（全部从近点出发）。
///
/// `stars` 是 [`crate::galaxy::build_nearby_stars`] 的返回；本模块只会挂在**它里面
/// 存在的**恒星帧下。找不到母恒星的条目跳过（并可在返回值里看出缺口）。
///
/// 追加语义：不清空世界。
pub fn build_exoplanet_systems(
    world: &mut CosmosWorld,
    stars: &crate::galaxy::StellarFrames,
) -> ExoplanetFrames {
    build_exoplanet_systems_with_phase(world, stars, |_| 0.0)
}

/// 同上，但每颗行星的**真近点角**由 `phase` 给出（弧度）。
///
/// 相位是**未测量**的量（见模块文档）。想让行星散开在不同轨道位置时用这个——
/// 注意那只是「在等价选项中挑一个」，不是数据。
pub fn build_exoplanet_systems_with_phase(
    world: &mut CosmosWorld,
    stars: &crate::galaxy::StellarFrames,
    phase: impl Fn(&Exoplanet) -> f64,
) -> ExoplanetFrames {
    let mut planets: Vec<(&'static str, FrameId)> = Vec::with_capacity(EXOPLANETS.len());
    let mut per_host: BTreeMap<&'static str, usize> = BTreeMap::new();

    for p in EXOPLANETS {
        // 母恒星帧必须存在——否则建出来的行星会挂在错误的坐标系里。
        let Some(star_frame) = stars.star(p.host_name) else {
            continue;
        };
        let Some((pos, _vel)) = orbit_state(p, phase(p), None) else {
            // 根数退化：跳过而非塞原点。落在恒星中心的行星会让引力算成 1/0。
            continue;
        };
        let frame = world.frames_mut().graph_mut().add_child_leveled(
            star_frame,
            Offset::from_vector(pos),
            // 行星自转轴倾角**未测量**（系外行星的 obliquity 目前只有极少数测出来，
            // 而且本数据层没有这个字段）→ 单位四元数。
            None,
            // 自转速率同样未测量 → 0。
            Vector::ZERO,
            FrameLevel::Planet,
        );
        let Ok(frame) = frame else {
            continue;
        };
        world.frames_mut().graph_mut().set_name(frame, Some(p.name));
        planets.push((p.name, frame));
        *per_host.entry(p.host_name).or_insert(0) += 1;
    }

    ExoplanetFrames { planets, per_host }
}

/// 把系外行星注册成**引力源**（`mass_earth` 未知的跳过）。
///
/// 返回注册了几颗。
///
/// # 为什么质量未知就跳过
///
/// 注册一个质量为 0 的源等于没注册（`GM=0` 产生 0 加速度），而注册一个**猜的**
/// 质量会静默改变整个系统动力学——后者比前者糟糕得多。`mass_earth` 是
/// `Option<f64>` 正是为了在这里做判断。
///
/// # 质量怎么变成 `GM`
///
/// `GM = M · G`，其中 `M = mass_earth × M⊕`。这里必须用 `G`（不是 `SUN_GM`）：
/// 行星质量是以**地球质量**给出的，而 `SUN_GM` 只在「太阳质量倍数 → GM」那条
/// 路径上成立。用错会把 GM 算成 333 000 倍或 1/333 000。
pub fn register_exoplanet_gravity(world: &mut CosmosWorld, frames: &ExoplanetFrames) -> usize {
    use crate::gravity::CelestialSource;

    // 行星的 `CelestialBody` 要 `&'static`，所以按行星逐个建一份静态表。
    // 用 `OnceLock` 缓存：只在首次调用时构造。
    let bodies = planet_bodies();

    let mut registered = 0;
    for (name, frame) in &frames.planets {
        let Some(body) = bodies.iter().find(|b| b.name.eq_ignore_ascii_case(name)) else {
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // `position` 是**帧内坐标**（源声明了 `frame` 时）。行星就在自己帧的原点。
        //
        // 填根帧坐标是错的：`localize_celestials_for` 对同帧源直接采用
        // `src.position`，会把它当帧内坐标——引力源于是跑到 1e17 m 外，引力归零
        // 而不报错。详见 `galaxy::register_stellar_gravity` 的注释。
        source.position = Vector::ZERO;
        source.frame = Some(*frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}

/// 行星的 `CelestialBody` 表（`mass_earth` 未知的不在里面）。
pub fn planet_bodies() -> &'static Vec<mps_formula::celestial_data::CelestialBody> {
    use std::sync::OnceLock;
    static BODIES: OnceLock<Vec<mps_formula::celestial_data::CelestialBody>> = OnceLock::new();
    BODIES.get_or_init(|| {
        EXOPLANETS
            .iter()
            .filter_map(|p| {
                let mass_kg = p.mass_kg()?;
                let radius = p.radius_meters();
                Some(mps_formula::celestial_data::CelestialBody {
                    name: p.name,
                    // 行星质量 × G（**不是** SUN_GM：质量以地球质量给出）。
                    gm: mass_kg * GRAVITATIONAL_CONSTANT,
                    equatorial_radius: radius,
                    // 系外行星的扁率与多极矩全部未测量 → 按球/点质量处理。
                    flattening: 0.0,
                    rotation_rate: 0.0,
                    j2: 0.0,
                    j3: 0.0,
                    j4: 0.0,
                    j5: 0.0,
                    j6: 0.0,
                    max_degree: 0,
                    c_coeffs: &[],
                    s_coeffs: &[],
                    ref_radius: radius,
                    surface_density: 0.0,
                    scale_height: 0.0,
                    solar_pressure_constant: 0.0,
                })
            })
            .collect()
    })
}

/// 牛顿引力常数（CODATA 2018）。
///
/// 这里**必须**用它而不是 `SUN_GM`：系外行星的质量以**地球质量**给出，换算成 `GM`
/// 只能走 `M·G`。`SUN_GM` 只适用于「太阳质量倍数」那条路径（见
/// `mps_formula::stellar_bodies`）。
const GRAVITATIONAL_CONSTANT: f64 = 6.674_30e-11;

/// 某颗恒星的所有已建行星帧。
pub fn planets_of<'a>(
    frames: &'a ExoplanetFrames,
    host: &str,
) -> impl Iterator<Item = (&'static str, FrameId)> + 'a {
    let names: Vec<&'static str> = exoplanets_of(host).map(|p| p.name).collect();
    frames
        .planets
        .iter()
        .filter(move |(n, _)| names.contains(n))
        .map(|(n, f)| (*n, *f))
}
/// 按名字取行星的 `CelestialBody`（大小写不敏感）。`None` = 不在表里。
///
/// 世界快照需要它：归档存的是**名字**而不是表下标，这样 `EXOPLANETS` 重排时
/// 旧档不会静默指到另一颗行星上。
pub fn planet_body(name: &str) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    planet_bodies()
        .iter()
        .find(|b| b.name.eq_ignore_ascii_case(name))
}
