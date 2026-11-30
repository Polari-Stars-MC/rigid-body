//! 用预置星表**在银河系里建出其他恒星系**的帧树。
//!
//! # 为什么需要这一层
//!
//! [`crate::solar_system::build_solar_system`] 只建一个太阳系（星域 `(0,0,0)`）。
//! `mps_formula::galaxy_data` 有 29 颗邻近恒星的坐标与参数，但它们只是**数据**——
//! 要成为世界里的东西，得有帧。本模块把「星表条目」变成「帧树」。
//!
//! # 每个恒星系是一棵子树
//!
//! ```text
//! Galaxy(2)                       ← 银河系（已存在或由本模块补建）
//!   └─ Sector(3)  索引 (3,-4,-1)   ← 比邻星所在的星域
//!        └─ Star(5) "Proxima Centauri"
//! ```
//!
//! **同一星域里的多颗恒星共用同一个 `Sector` 帧**——这是星域的意义：它是「一块
//! 空间」，不是「一颗恒星的容器」。比邻星与半人马座 α 都在 `(3,-4,-1)`，两者是
//! 兄弟帧。
//!
//! # 坐标怎么摆
//!
//! 恒星在星域内的位置取 [`StarSystem::offset_within_sector`]——那是「银道坐标减去
//! 星域原点」，是个**小量**（< 0.95 光年），符合「帧内小坐标 + 帧间大偏移」的
//! 分层设计。星域索引本身承载「在哪一片空间」。
//!
//! # 不做什么
//!
//! - **不建行星**：`galaxy_data` 只记 `known_planets: u8`（数量），没有轨道根数。
//!   编出来是污染——见 ADR-0059 的「仍然没有的」。
//! - **不建引力源**：恒星的质量/光度是数据，把它变成 `CelestialSource` 需要
//!   `GM` 与多极矩，而 `CelestialBodyId` 是封闭枚举（装不下比邻星）。要做得先扩
//!   那套枚举，属于另一层设计。
//! - **不改现有的太阳系帧**：如果世界里已经有太阳系（星域 `(0,0,0)`），本模块
//!   复用它的 `Galaxy` 帧，并且在**同一星域**的情况下复用 `Sector` 帧。

use crate::frames::{FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use crate::world::CosmosWorld;
use mps_formula::galaxy_data::{NEARBY_STARS, StarSystem};
use rapier3d::prelude::{Rotation, Vector};
use std::collections::BTreeMap;

/// 建好的恒星系帧。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StellarFrames {
    /// 银河系帧。
    pub galaxy: FrameId,
    /// 星域索引 → 星域帧。
    pub sectors: BTreeMap<(i128, i128, i128), FrameId>,
    /// 恒星名 → 恒星帧（按星表顺序）。
    pub stars: Vec<(&'static str, FrameId)>,
}

impl StellarFrames {
    /// 按名字取恒星帧。
    pub fn star(&self, name: &str) -> Option<FrameId> {
        self.stars
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, f)| *f)
    }
}

/// 把**整个星表**建进 `world`（追加）。
///
/// `galaxy` 是银河系帧：传 `None` 时本模块自己建一个（`Universe → Domain → Galaxy`）；
/// 传 `Some` 时用它（通常是 `build_solar_system` 返回的那个，避免两条银河系）。
///
/// 失败返回 `FrameError`（层级校验拒绝，或索引超出精确半径）。
pub fn build_nearby_stars(
    world: &mut CosmosWorld,
    galaxy: Option<FrameId>,
) -> Result<StellarFrames, crate::frames::FrameError> {
    let galaxy = match galaxy {
        Some(g) => g,
        None => create_galaxy(world)?,
    };

    // 星域帧按索引去重：同一星域的多颗恒星共用一帧。
    let mut sectors: BTreeMap<(i128, i128, i128), FrameId> = BTreeMap::new();
    let mut stars: Vec<(&'static str, FrameId)> = Vec::with_capacity(NEARBY_STARS.len());

    for s in NEARBY_STARS {
        let Some(index) = s.sector_index() else {
            // 索引算不出来（距离非有限）→ 跳过而非塞个原点：一颗落在银心的恒星
            // 会让引力算成 1/0，比「少一颗」糟糕得多。
            continue;
        };
        let sector = match sectors.get(&index) {
            Some(f) => *f,
            None => {
                let f = world.frames_mut().graph_mut().add_sector(
                    galaxy,
                    SectorLattice::new(s.sector_edge_exp())
                        .ok_or(crate::frames::FrameError::SectorIndexOutOfRange)?,
                    SectorIndex::new(index.0, index.1, index.2),
                )?;
                // 星域名：用索引描述「这一片空间」，不是恒星名（一域多星）。
                let name = format!("星域 ({}, {}, {})", index.0, index.1, index.2);
                world.frames_mut().graph_mut().set_name(f, Some(&name));
                sectors.insert(index, f);
                f
            }
        };

        let (ox, oy, oz) = s.offset_within_sector().unwrap_or((0.0, 0.0, 0.0));
        let star = world.frames_mut().graph_mut().add_child_leveled(
            sector,
            Offset::new(ox, oy, oz),
            Some(tilt_rotation(s)),
            Vector::new(0.0, 0.0, s.rotation_rate()),
            FrameLevel::Star,
        )?;
        world.frames_mut().graph_mut().set_name(star, Some(s.name));
        stars.push((s.name, star));
    }

    Ok(StellarFrames {
        galaxy,
        sectors,
        stars,
    })
}

/// 建一条 `Universe → Domain → Galaxy` 骨架（世界里还没有银河系时用）。
fn create_galaxy(world: &mut CosmosWorld) -> Result<FrameId, crate::frames::FrameError> {
    use crate::domain::{DomainIndex, DomainLattice};
    let universe = world
        .frames_mut()
        .graph_mut()
        .add_root_leveled(FrameLevel::Universe);
    let domain = world.frames_mut().graph_mut().add_domain(
        universe,
        DomainLattice::default_domain(),
        DomainIndex::new(0, 0, 0),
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
    Ok(galaxy)
}

/// 自转轴倾角 → 姿态四元数（与 `solar_system` 同一约定）。
///
/// 恒星自转轴倾角**目前没有测量数据**（`galaxy_data` 里全是 0），所以这里
/// 实际上得到单位四元数。保留函数是为了让「有数据时自动生效」——把
/// `obliquity_deg` 填上就会转动，不必改代码。
fn tilt_rotation(s: &StarSystem) -> Rotation {
    let half = s.obliquity_deg.to_radians() / 2.0;
    Rotation::from_xyzw(half.sin(), 0.0, 0.0, half.cos())
}

/// 一颗恒星在银河系坐标系里的**星域原点 + 帧内偏移**（m）。
///
/// 这是 [`build_nearby_stars`] 计算帧时用的同一套量，单独暴露给调用方做校验或
/// 自己摆帧。
pub fn stellar_position(s: &StarSystem) -> Option<(f64, f64, f64)> {
    s.galactic_xyz_meters().into()
}

/// 编译期钉住：星表非空。
const _: () = {
    assert!(!NEARBY_STARS.is_empty());
};
/// 把星表里的恒星**注册成引力源**（需要先调用 [`build_nearby_stars`]）。
///
/// 返回注册了几颗。每颗恒星的引力源：
///
/// - `body` 来自 [`mps_formula::stellar_bodies::stellar_body`]（GM 由质量倍数 ×
///   `SUN_GM` 换算，J2..J6 全 0 = 未测量）；
/// - `frame` 是它的 `Star` 帧，`position` 是帧内**零**（恒星就在自己帧的原点）；
/// - `max_sh_degree = 0`（点质量；恒星的球谐需要专门测光数据）。
///
/// # 为什么不自动调用
///
/// 引力源的**数量直接决定每步的力评估成本**。29 颗恒星 + 它们的行星会让一个
/// 只有一艘飞船的场景每步算 30 次引力——而大多数场景只关心**最近的那一颗**。
/// 所以「建帧」（便宜、必要的拓扑）与「注册引力源」（贵、可选）分开，由调用方
/// 决定。要全注册就调这个；只要几颗就 `add_celestial` 自己挑。
pub fn register_stellar_gravity(world: &mut CosmosWorld, frames: &StellarFrames) -> usize {
    use crate::gravity::CelestialSource;
    let mut registered = 0;
    for (name, star_frame) in &frames.stars {
        let Some(body) = mps_formula::stellar_bodies::stellar_body(name) else {
            // 星表里有、引力源表里没有 —— 不该发生（两张表同源），跳过而非 panic。
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // **position 是根帧坐标，不是帧内坐标**（见 CelestialSource::offset_to_localized
        // 的文档）。恒星在自己帧的原点，但那个原点在根帧里是 1e16 m 量级的偏移——
        // 传 ZERO 会让引力源跑到世界原点去，加速度差好几个数量级，而且**不报错**。
        source.position = world
            .frames()
            .graph()
            .origin_in_root(*star_frame)
            .map(|p| p.to_vector())
            .unwrap_or(Vector::ZERO);
        source.frame = Some(*star_frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}

/// 只注册**离太阳最近**的 `n` 颗恒星（按星表顺序，星表已按距离排序）。
///
/// 这是「性能敏感场景」的入口：29 颗全注册通常没必要，最近的几颗才是真正影响
/// 轨道的。返回注册了几颗。
pub fn register_nearest_stellar_gravity(
    world: &mut CosmosWorld,
    frames: &StellarFrames,
    n: usize,
) -> usize {
    use crate::gravity::CelestialSource;
    let mut registered = 0;
    for (name, star_frame) in frames.stars.iter().take(n) {
        let Some(body) = mps_formula::stellar_bodies::stellar_body(name) else {
            continue;
        };
        let mut source = CelestialSource::new(body, 0);
        // **position 是根帧坐标，不是帧内坐标**（见 CelestialSource::offset_to_localized
        // 的文档）。恒星在自己帧的原点，但那个原点在根帧里是 1e16 m 量级的偏移——
        // 传 ZERO 会让引力源跑到世界原点去，加速度差好几个数量级，而且**不报错**。
        source.position = world
            .frames()
            .graph()
            .origin_in_root(*star_frame)
            .map(|p| p.to_vector())
            .unwrap_or(Vector::ZERO);
        source.frame = Some(*star_frame);
        world.add_celestial(source);
        registered += 1;
    }
    registered
}
