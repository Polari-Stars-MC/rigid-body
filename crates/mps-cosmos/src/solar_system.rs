//! 用预置星历**直接搭出太阳系**的帧树。
//!
//! # 它解决什么
//!
//! 一个「太阳系」在分层坐标里是这样一个东西：
//!
//! ```text
//! Universe(0)
//!   └─ Domain(1)          ← 宇宙域 (0,0,0)，边长 2^80 m
//!        └─ Galaxy(2)     ← 银河系
//!             └─ Sector(3)← 星域 (0,0,0)，边长 2^53 m
//!                  ├─ Star(5)    ← 太阳
//!                  │    ├─ Planet(6) ← 水星/金星/地球/…
//!                  │    │    └─ Satellite(7)
//!                  │    └─ …
//! ```
//!
//! 手工建这棵树要写几十行 `add_child_leveled`，每个原点都要从根数换算，而且
//! **姿态**（自转轴倾角）与**角速度**（恒星自转周期）都要跟上。任何一处算错都
//! 不会报错——只会让太阳系长得不像太阳系。所以这件事值得有一个入口。
//!
//! # 原点为什么取自星历而不是「摆成一圈」
//!
//! 行星的原点是它在 J2000 时刻的**日心位置**（相对太阳）。这样：
//!
//! - 帧内坐标是小的（行星附近几百米到几千公里），`f64` 精度足够；
//! - 帧间偏移是大数（1e11 m 量级），由 `Offset`（`f64` 对 + 整数和）承载，
//!   不损失精度；
//! - 「时间 = J2000 + Δ」时，只需把行星原点沿轨道推进，不必重算整棵树。
//!
//! # 不做什么
//!
//! - **不建卫星**：`celestial_data` 里有地月等卫星的轨道半径，但预置表只到行星。
//!   卫星要用 [`crate::satellite_builder`] 单独加，因为它还牵扯质量/惯量。
//! - **不建 n-body 引力源**：那是世界级配置，由调用方决定要不要开（开与不开的
//!   性能差别很大）。本模块只保证**帧树 + 姿态 + 角速度**是对的。
//! - **不设时间戳**：时间由调用方给（`CosmosWorld::set_timestamp`）。

use crate::domain::{DomainIndex, DomainLattice};
use crate::frames::{FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use crate::world::CosmosWorld;
use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
use mps_formula::ephemeris::{AU_METERS, SolarSystemBody, solar_system_body};
use rapier3d::prelude::{Rotation, Vector};

/// 建好的太阳系里各帧的句柄。
///
/// 全部给出来是因为调用方总要拿它们挂体/挂引力源——让调用方自己再 `ids().find()`
/// 一遍既慢又容易挂错帧（挂到隔壁行星的帧不会报错，只会让轨道完全不对）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SolarSystemFrames {
    /// 宇宙根帧。
    pub universe: FrameId,
    /// 宇宙域 `(0,0,0)`。
    pub domain: FrameId,
    /// 银河系。
    pub galaxy: FrameId,
    /// 星域 `(0,0,0)`。
    pub sector: FrameId,
    /// 太阳帧。
    pub sun: FrameId,
    /// 各行星帧，按 `SOLAR_SYSTEM` 的顺序（太阳在索引 0，这里从 1 开始）。
    pub planets: Vec<(CelestialBodyId, FrameId)>,
}

impl SolarSystemFrames {
    /// 按天体 id 取帧。
    pub fn planet(&self, id: CelestialBodyId) -> Option<FrameId> {
        self.planets.iter().find(|(b, _)| *b == id).map(|(_, f)| *f)
    }
}

/// 用预置星历把太阳系建进 `world`（**追加**到现有帧图，不清空世界）。
///
/// `days_since_j2000` 决定行星摆在轨道上的哪个位置；传 `0.0` 就是 J2000 时刻。
///
/// 返回各帧句柄。失败时返回 `FrameError`（帧图层级校验拒绝，例如世界里已经有一个
/// 不合法的根帧）。
///
/// # 太阳系的域归属
///
/// 域索引取预置表里的 `domain_index`（全是 `(0,0,0)`）。这不是偷懒：域边长
/// `2^80 m ≈ 1.28 亿光年`，而银河系直径才 ~10 万光年——**整个银河系都在一个域里**，
/// 太阳系当然也在域 `(0,0,0)` 的星域 `(0,0,0)` 里。将来把场景挪到别的星系，
/// 改的是预置表里的那两个索引，不是这里。
pub fn build_solar_system(
    world: &mut CosmosWorld,
    days_since_j2000: f64,
) -> Result<SolarSystemFrames, crate::frames::FrameError> {
    let earth = solar_system_body(CelestialBodyId::Earth).expect("Earth is in the table");

    // --- Universe → Domain → Galaxy → Sector ---
    let universe = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = world.frames_mut().graph_mut().add_domain(
        universe,
        DomainLattice::new(earth.domain_edge_exp)
            .ok_or(crate::frames::FrameError::DomainIndexOutOfRange)?,
        DomainIndex::new(
            earth.domain_index.0,
            earth.domain_index.1,
            earth.domain_index.2,
        ),
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(domain, Some("本星系群"));

    let galaxy = world.frames_mut().graph_mut().add_child_leveled(
        domain,
        Offset::ZERO,
        None,
        Vector::ZERO,
        FrameLevel::Galaxy,
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(galaxy, Some("银河系"));

    let sector = world.frames_mut().graph_mut().add_sector(
        galaxy,
        SectorLattice::new(earth.sector_edge_exp)
            .ok_or(crate::frames::FrameError::SectorIndexOutOfRange)?,
        SectorIndex::new(
            earth.sector_index.0,
            earth.sector_index.1,
            earth.sector_index.2,
        ),
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(sector, Some("猎户臂"));

    // --- 太阳 ---
    let sun_body = solar_system_body(CelestialBodyId::Sun).expect("Sun is in the table");
    let sun = world.frames_mut().graph_mut().add_child_leveled(
        sector,
        Offset::ZERO,
        Some(tilt_rotation(sun_body)),
        Vector::new(0.0, 0.0, sun_body.rotation_rate()),
        FrameLevel::Star,
    )?;
    world
        .frames_mut()
        .graph_mut()
        .set_name(sun, Some(sun_body.name));

    // --- 行星 ---
    let mut planets = Vec::new();
    let mu = get_celestial_body(CelestialBodyId::Sun).gm;
    for body in &mps_formula::ephemeris::SOLAR_SYSTEM {
        if body.celestial_id == CelestialBodyId::Sun {
            continue;
        }
        let Some(st) = body.state_at(days_since_j2000, mu) else {
            // 根数退化：跳过而不是塞一个 (0,0,0) 的原点。一个落在太阳中心的行星
            // 会让引力算成 1/0，比「少一颗行星」糟糕得多。
            continue;
        };
        let origin = Offset::new(st.position.x, st.position.y, st.position.z);
        let id = world.frames_mut().graph_mut().add_child_leveled(
            sun,
            origin,
            Some(tilt_rotation(body)),
            Vector::new(0.0, 0.0, body.rotation_rate()),
            FrameLevel::Planet,
        )?;
        world.frames_mut().graph_mut().set_name(id, Some(body.name));
        planets.push((body.celestial_id, id));
    }

    Ok(SolarSystemFrames {
        universe,
        domain,
        galaxy,
        sector,
        sun,
        planets,
    })
}

/// 自转轴倾角 → 姿态四元数。
///
/// 倾角是**自转轴相对轨道法线**的夹角，所以绕 x 轴转 `obliquity` 就够了（取
/// x 轴为「轨道面内的一条参考线」）。真正的历表还要一个「本初子午线朝哪」的
/// 参数（`W` 角）；这里没有那个数据，所以姿态的**绕轴自转相位**是任意的。
///
/// 这一点必须说清楚：**倾角是对的，自转相位不是**。对「季节 / 日照角度 / 环朝向」
/// 这类问题倾角就够；对「某个时刻某条经线正对太阳」这类问题不够，那要靠
/// `cosmos` 的角速度从某个参考时刻积分出来。
fn tilt_rotation(body: &SolarSystemBody) -> Rotation {
    let half = (body.obliquity_deg.to_radians()) / 2.0;
    // 绕单位 x 轴转 `obliquity`：q = (sin(θ/2), 0, 0, cos(θ/2))。
    Rotation::from_xyzw(half.sin(), 0.0, 0.0, half.cos())
}

/// 一个行星在 J2000+`days` 时刻的**日心位置**（m），相对太阳。
///
/// 这是 [`build_solar_system`] 计算原点用的同一个函数，单独暴露是为了让调用方
/// 能在不重建帧树的情况下推进行星（改 `set_origin` 即可）。
pub fn heliocentric_position(body: &SolarSystemBody, days_since_j2000: f64) -> Option<Vector> {
    let mu = get_celestial_body(CelestialBodyId::Sun).gm;
    let st = body.state_at(days_since_j2000, mu)?;
    Some(Vector::new(st.position.x, st.position.y, st.position.z))
}

/// 天文单位（m），转出去给调用方用，省得它们 import `mps-formula`。
pub const AU: f64 = AU_METERS;
