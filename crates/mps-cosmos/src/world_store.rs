//! 世界的**整档快照**：把整个宇宙（配置 + 帧图 + 所有体 + 引力源）写进一个文件。
//!
//! [ADR-0056] §7 的 `domain_store` 存的是**一个域**：它把域子树的拓扑/状态/名字都存
//! 了，但**不存体的定义**（质量、惯量、体型、阻尼）。所以那份档只能「同进程读回」：
//! 宿主必须先把体用同样的参数重建一遍，档里的状态才有地方落。
//!
//! 本模块补上缺口：`WorldArchive` 连**体的定义**一起存，于是
//!
//! ```text
//! 存盘 → 进程退出 → 新进程读回 → 继续 step
//! ```
//!
//! 才真正成立（冷启动）。
//!
//! # 存什么、为什么
//!
//! | 内容 | 为什么必须存 |
//! | --- | --- |
//! | 世界配置（`dt` / 积分器 / 软化 / 重力锚 / 求解迭代 / CCD） | 不存就用默认值跑，轨迹从第一步就分叉 |
//! | 时间戳（`i64` 微秒） | 续跑要接在同一个时间轴上 |
//! | 帧图（拓扑 / 层级 / 名字 / 原点 / 姿态 / 角速度 / 星域 / 宇宙域） | 见 ADR-0054/0055/0056 |
//! | **体的定义**：质量、主惯量、体型、`gravity_scale`、阻尼 | 这些是**输入**，不是坐标能推出来的 |
//! | 体的状态：帧、帧内坐标、速度、姿态 | 权威状态（ADR-0050） |
//! | n-body 引力源（句柄 + 质量） | 少了它，天体之间不再互相吸引——而**没有任何数值会报错** |
//! | 天体源（`CelestialSource` 的位置/帧） | 同上 |
//!
//! # 刻意不存
//!
//! - **碰撞体**：`mps-cosmos` 从不创建 collider（`satellite_builder` 只设惯量），所以
//!   没有可存的几何。真要存碰撞体是 `mps-core` 世界的事。
//! - **半径**：刚体上只留派生的惯量，半径本身读不回来。硬存半径就得反解
//!   `I = 2/5 m r²`，而那在 `r` 很小时数值不稳。存**惯量**是精确的、也是真正被用到的量。
//!
//! # 格式（v1）
//!
//! 与 `domain_store` 同一套原语（LEB128 varint、zigzag、FNV-1a 校验和、原子写），
//! 所以两边的健壮性行为一致。
//!
//! ```text
//! u32 magic "MPSW" | u16 version | u8 reserved | u64 checksum
//! varint timestamp_micros（zigzag）
//! 配置：varint dt 位 / 3×f64 gravity / varint 迭代 / varint ccd / f64 软化 /
//!       u8 积分器 / varint verlet 子步 / u8 有无中心天体 [+ 天体 id]
//! varint frame_count | 每帧见下
//! varint body_count  | 每体见下
//! varint nbody_count | 每源 { varint idx_delta, varint gen, f64 mass }
//! varint celestial_count | 每源 { u8 body_id, 3×f64 位置, varint frame_plus1, varint max_degree }
//! ```

use crate::frames::{FrameId, FrameLevel};
use crate::offset::{Offset, Position};
use crate::sector::SectorIndex;
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};
use std::fs;
use std::io::{Error, ErrorKind, Result};
use std::path::{Path, PathBuf};

use crate::domain_store::{
    get_f64, get_i128, get_quat, get_str, get_varint, put_f64, put_i128, put_quat, put_str,
    put_varint, unzigzag_i64, zigzag_i64,
};

/// 世界快照魔数（小端写为 `MPSW`）。
pub const WORLD_ARCHIVE_MAGIC: u32 = 0x5753_504D;
/// 世界快照格式版本。
pub const WORLD_ARCHIVE_VERSION: u16 = 5;
/// 能读的最旧版本。
///
/// 迁移策略：**新字段一律可缺省**，所以旧档能被新程序读（from_v1 只补默认值）。
/// 反过来不成立——旧程序读新档必须拒绝，因为缺字段无法补。
pub const WORLD_ARCHIVE_MIN_VERSION: u16 = 1;
/// 世界快照扩展名。
pub const WORLD_ARCHIVE_EXT: &str = "mpsworld";

/// 帧记录里的字段存在位。
const F_ORIGIN: u8 = 1 << 0;
const F_ROTATION: u8 = 1 << 1;
const F_OMEGA: u8 = 1 << 2;
const F_NAME: u8 = 1 << 3;
const F_SECTOR: u8 = 1 << 4;
const F_DOMAIN: u8 = 1 << 5;
const F_KNOWN: u8 = F_ORIGIN | F_ROTATION | F_OMEGA | F_NAME | F_SECTOR | F_DOMAIN;

/// 体记录里的字段存在位。
const B_ANGVEL: u8 = 1 << 0;

/// 体带姿态四元数（v3 新增）。
const B_ROTATION: u8 = 1 << 1;
const B_KNOWN: u8 = B_ANGVEL | B_ROTATION;

/// 快照里的一帧。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedFrame {
    /// 帧号。
    pub id: FrameId,
    /// 父帧。
    pub parent: Option<FrameId>,
    /// 层级。
    pub level: Option<FrameLevel>,
    /// 名字。
    pub name: Option<String>,
    /// 原点（父帧坐标）。
    pub origin: Offset,
    /// 姿态（父帧相对）。
    pub rotation: Rotation,
    /// 角速度。
    pub omega: Vector,
    /// 星域格点元数据。
    pub sector: Option<(SectorIndex, u32)>,
    /// 宇宙域元数据（96 字节索引 + 边长指数）。
    pub domain: Option<([u8; 96], u32)>,
}

/// 快照里的一个体：**定义**（重建所需）+ **状态**（权威值）。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedBody {
    /// 句柄。
    pub handle: RigidBodyHandle,
    /// 体型。
    pub body_type: RigidBodyType,
    /// 质量（kg）。
    pub mass: f64,
    /// 主惯量对角（kg·m²）。
    pub principal_inertia: Vector,
    /// `gravity_scale`。
    pub gravity_scale: f64,
    /// 线性阻尼。
    pub linear_damping: f64,
    /// 角阻尼。
    pub angular_damping: f64,
    /// 质心（局部）。
    pub local_com: Vector,
    /// 所属帧；`None` = 根帧。
    pub frame: Option<FrameId>,
    /// 权威位置（帧内；无帧时是根帧坐标）。
    pub position: Position,
    /// 权威速度。
    pub velocity: Vector,
    /// 角速度。
    pub angular_velocity: Vector,
    /// 姿态（四元数）。单位四元数表示「正立」，此时不占文件字节。
    pub rotation: Rotation,
}

/// 一个 n-body 引力源。
///
/// **不能只存质量**：`NBodySource` 还带「不规则质量分布的离散质点」与近场参数。
/// 只存 `gm` 会让不规则源在读回后退化成单质点——引力变了，而**没有任何数值会报错**
/// （轨迹只是慢慢分叉）。这类静默降级正是本模块最该避免的。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedNBody {
    /// 源刚体句柄。
    pub handle: RigidBodyHandle,
    /// 总引力参数 `G·mass`。
    pub gm: f64,
    /// 离散质点（局部坐标 + 各自 `gm`）。
    pub points: Vec<(Vector, f64)>,
    /// 质点分布边界球半径；`0` = 不启用近场分支。
    pub bounding_radius: f64,
    /// 近场阈值倍率；`0` = 用模块默认。
    pub near_field_factor: f64,
}

/// 一个天体源。
///
/// 存的是 `CelestialSource` 的**全部可写字段**，不只是位置：`enabled` 与预过滤的
/// J 带谐系数都会改变力律。只存位置会让读回后的世界引力悄悄变了——轨迹只是慢慢
/// 分叉，不会报错。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedCelestial {
    /// 天体数据 id（`CelestialBodyId` 的稳定序号）。
    ///
    /// 非太阳系天体（恒星 / 系外行星）写 `CELESTIAL_ID_UNKNOWN`，真身份在
    /// `body_kind` + `body_name` 里。
    pub body_id: u8,
    /// 非太阳系天体的类别；`None` = 太阳系天体（用 `body_id`）。
    ///
    /// 为 `Some` 时 `body_id` 必须是 `CELESTIAL_ID_UNKNOWN`。
    pub body_kind: Option<CelestialBodyKind>,
    /// 非太阳系天体的**名字**。
    ///
    /// 存名字而不是表下标：`NEARBY_STARS` / `EXOPLANETS` 重排时下标会静默指到
    /// 另一个天体上，而名字不会。代价是每个源多几十字节——天体源通常只有个位数。
    pub body_name: Option<String>,
    /// 位置（所在帧坐标）。
    pub position: Vector,
    /// 所在帧；`None` = 根帧。
    pub frame: Option<FrameId>,
    /// 球谐展开阶数。
    pub max_sh_degree: u32,
    /// 是否参与求力。
    pub enabled: bool,
    /// 预过滤的 J 带谐系数（有效长度见 `j_zonal_n`）。
    pub j_zonal: [f64; 5],
    /// `j_zonal` 的有效长度。
    pub j_zonal_n: u8,
}

/// 快照里的一个**已登记域**。
///
/// 注册表状态是世界状态的一部分：不存它，冷启动后「已卸载的域」会消失——而那些域
/// 里的体在快照里存的是**冻结后的 Fixed 体型**（domain_unload 会冻结它们）。
/// 于是恢复出来的世界里，那些体永久静止，且没有任何错误。
#[derive(Clone, Debug, PartialEq)]
pub struct ArchivedDomainSlot {
    /// 域帧。
    pub frame: FrameId,
    /// 是否已加载（false = 卸载态，恢复后要重新冻回去）。
    pub loaded: bool,
}

/// 整个世界的快照。
#[derive(Clone, Debug, PartialEq)]
pub struct WorldArchive {
    /// 时间戳（`i64` 微秒）。
    pub timestamp: i64,
    /// 积分步长（秒）。
    pub dt: f64,
    /// 全局重力锚。
    pub gravity: Vector,
    /// 约束求解迭代。
    pub solver_iterations: u32,
    /// CCD 子步。
    pub ccd_substeps: u32,
    /// n-body 软化平方项。
    pub n_body_softening_sq: f64,
    /// 积分器编号（`OrbitIntegration` 的稳定序号）。
    pub integrator: u8,
    /// Verlet 子步数。
    pub verlet_substeps: u32,
    /// 帧表（按 id 升序）。
    pub frames: Vec<ArchivedFrame>,
    /// 体表（按句柄升序）。
    pub bodies: Vec<ArchivedBody>,
    /// n-body 引力源表。
    pub n_body: Vec<ArchivedNBody>,
    /// 天体源表。
    pub celestials: Vec<ArchivedCelestial>,
    /// 域注册表（含各自加载态）。
    pub domains: Vec<ArchivedDomainSlot>,
    /// 共享 arena 的**容量**（max_bodies, max_commands）；None = 没开 arena。
    ///
    /// 只存容量不存内容：arena 是宿主映射的输出通道，不是世界状态。
    pub arena: Option<(u32, u32)>,
    /// 太阳位置（光压/太阳风的方向基准，v4）。
    ///
    /// 不存的话冷启动后它回到「当前世界」的值——光压方向静默变了，而轨迹只是
    /// 慢慢偏，不会报错。
    pub sun_position: Vector,
    /// 中心天体的稳定 id（CelestialBodyId 序号；None = 没有）。
    pub central_body: Option<u8>,
    /// 自适应子步开关（v4）。
    pub adaptive_substeps: bool,
    /// 自适应子步容差。
    pub adaptive_tolerance: f64,
    /// 相对论修正模式的稳定序号。
    pub relativistic_correction: u8,
}

/// 写入统计。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WorldArchiveStats {
    /// 落盘字节数。
    pub bytes: usize,
}

/// 冷启动（CosmosWorld::restore_world）的失败原因。
///
/// 每一项都是「宁可拒绝也不猜」的分支：猜错的后果是引力或体型悄悄变了，而轨迹
/// 只是慢慢分叉，不会报错。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum WorldStoreError {
    /// 归档里的非太阳系天体名字在当前表里不存在（构建版本不同）。
    UnknownCelestialName(String),
    /// 档案里的积分器序号不认识（档案比本程序新）。
    UnknownIntegrator(u8),
    /// 重建出的帧号与档案不符（拓扑不自洽）。
    FrameIdMismatch {
        /// 档案里的帧号。
        expected: u32,
        /// 重建出来的帧号。
        got: u32,
    },
    /// 重建出的体句柄与档案不符。
    HandleMismatch {
        /// 档案里的 (下标, 世代)。
        expected: (u32, u32),
        /// 重建出来的 (下标, 世代)。
        got: (u32, u32),
    },
    /// 档案里有 SoftFrame 体型：宇宙世界不会产生它。
    UnsupportedBodyType,
    /// 档案里的天体 id 不认识。
    UnknownCelestial(u8),
    /// 档案里的相对论修正序号不认识。
    UnknownRelativistic(u8),
    /// 帧图拒绝了重建。
    Frame(crate::frames::FrameError),
    /// arena 容量被拒（超上限或参数非法）。
    ArenaRejected {
        /// 档案里的 max_bodies。
        max_bodies: u32,
        /// 档案里的 max_commands。
        max_commands: u32,
    },
}

/// 反查天体数据的稳定 id（按 CelestialBody 的静态引用比对，找不到返回 0 = 太阳）。
/// celestial_id_of 的「不认识」哨兵（`0`..=9 都是合法 id）。
pub const CELESTIAL_ID_UNKNOWN: u8 = u8::MAX;

/// 非太阳系天体的类别。
///
/// `CelestialBodyId` 是只有 10 个太阳系天体的**封闭枚举**，装不下比邻星或
/// TRAPPIST-1 e。恒星与系外行星各有自己的 `&'static CelestialBody` 表
/// （`mps_formula::stellar_bodies` / `crate::exoplanets`），归档用这个枚举标明
/// 「该去哪一个表里找」。
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CelestialBodyKind {
    /// 邻近恒星（`mps_formula::stellar_bodies`）。
    Stellar,
    /// 系外行星（`crate::exoplanets`）。
    Exoplanet,
}

impl CelestialBodyKind {
    /// 归档用的稳定编码（**不要改这些数字**：改了旧档就读不出）。
    pub const fn code(self) -> u8 {
        match self {
            Self::Stellar => 0,
            Self::Exoplanet => 1,
        }
    }

    /// 从归档字节还原；未知编码返回 `None`。
    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Stellar),
            1 => Some(Self::Exoplanet),
            _ => None,
        }
    }
}

/// 一个天体源的**身份**：太阳系 id，或（类别 + 名字）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CelestialIdentity {
    /// 太阳系天体（`CelestialBodyId` 的稳定序号 `0..=9`）。
    Solar(u8),
    /// 非太阳系天体。
    Named(CelestialBodyKind, String),
}

/// 解析一个 `&'static CelestialBody` 的身份。
///
/// 先按**地址**比对太阳系表（`get_celestial_body` 返回的都是 `&'static`），
/// 再在恒星表与行星表里按地址找。都找不到返回 `None`——那意味着这是一个
/// **宿主自己构造**、两张静态表里都没有的体，归档无法表达它（见
/// [`WorldStoreError::UnnamedCelestial`]）。
pub fn celestial_identity(
    body: &'static mps_formula::celestial_data::CelestialBody,
) -> Option<CelestialIdentity> {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};

    let ids = [
        CelestialBodyId::Sun,
        CelestialBodyId::Mercury,
        CelestialBodyId::Venus,
        CelestialBodyId::Earth,
        CelestialBodyId::Moon,
        CelestialBodyId::Mars,
        CelestialBodyId::Jupiter,
        CelestialBodyId::Saturn,
        CelestialBodyId::Uranus,
        CelestialBodyId::Neptune,
    ];
    for id in ids {
        if std::ptr::eq(get_celestial_body(id), body) {
            return Some(CelestialIdentity::Solar(id as u8));
        }
    }
    // 恒星表：按地址找（名字作为身份）。
    if let Some(b) = mps_formula::stellar_bodies::stellar_bodies()
        .iter()
        .find(|b| std::ptr::eq(*b, body))
    {
        return Some(CelestialIdentity::Named(
            CelestialBodyKind::Stellar,
            b.name.to_owned(),
        ));
    }
    // 系外行星表。
    if let Some(b) = crate::exoplanets::planet_bodies()
        .iter()
        .find(|b| std::ptr::eq(*b, body))
    {
        return Some(CelestialIdentity::Named(
            CelestialBodyKind::Exoplanet,
            b.name.to_owned(),
        ));
    }
    None
}

/// 按身份取回 `&'static CelestialBody`。
///
/// 找不到返回 `None`（归档里的名字在当前表里不存在——通常是构建版本不同）。
pub fn celestial_by_identity(
    identity: &CelestialIdentity,
) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    match identity {
        CelestialIdentity::Solar(id) => {
            mps_formula::celestial_data::celestial_body_id_from_u32(u32::from(*id))
                .map(mps_formula::celestial_data::get_celestial_body)
        }
        CelestialIdentity::Named(CelestialBodyKind::Stellar, name) => {
            mps_formula::stellar_bodies::stellar_body(name)
        }
        CelestialIdentity::Named(CelestialBodyKind::Exoplanet, name) => {
            crate::exoplanets::planet_body(name)
        }
    }
}

pub(crate) fn celestial_id_of(body: &'static mps_formula::celestial_data::CelestialBody) -> u8 {
    use mps_formula::celestial_data::{CelestialBodyId, get_celestial_body};
    // get_celestial_body 返回的都是 &'static，所以按地址比较即可。
    let ids = [
        CelestialBodyId::Sun,
        CelestialBodyId::Mercury,
        CelestialBodyId::Venus,
        CelestialBodyId::Earth,
        CelestialBodyId::Moon,
        CelestialBodyId::Mars,
        CelestialBodyId::Jupiter,
        CelestialBodyId::Saturn,
        CelestialBodyId::Uranus,
        CelestialBodyId::Neptune,
    ];
    for (i, id) in ids.iter().enumerate() {
        if std::ptr::eq(get_celestial_body(*id), body) {
            return i as u8;
        }
    }
    // **不退回 0**：0 是太阳的合法 id。落空时返回一个显式的「不认识」哨兵，让
    // 调用方决定是拒绝还是跳过——静默记成太阳会让 GM / 半径 / J2 全部换成一个
    // 完全不同的天体，而轨迹只是慢慢偏，不会报错。
    CELESTIAL_ID_UNKNOWN
}

/// 世界快照的读存器。
#[derive(Clone, Debug)]
pub struct WorldStore {
    root: PathBuf,
}

/// `OrbitIntegration` 的**稳定序号**（写进档案）。
///
/// 不用 `as u8`：`enum` 的默认判别值是**声明顺序**，插入一个新积分器就会让所有旧
/// 档案读错积分器——轨迹会以错误的阶数前进，而没有任何数值会报错。显式映射把
/// 「档案里的 2 到底指哪个积分器」变成一份可审的契约。
pub fn integrator_code(i: crate::world::OrbitIntegration) -> u8 {
    use crate::world::OrbitIntegration as I;
    match i {
        I::RapierForce => 0,
        I::Verlet => 1,
        I::Yoshida4 => 2,
        I::ForestRuth8 => 3,
        I::Yoshida4Kahan => 4,
        I::ForestRuth8Kahan => 5,
    }
}

/// 稳定序号 → `OrbitIntegration`。未知序号返回 `None`（不猜默认值）。
pub fn integrator_from_code(code: u8) -> Option<crate::world::OrbitIntegration> {
    use crate::world::OrbitIntegration as I;
    Some(match code {
        0 => I::RapierForce,
        1 => I::Verlet,
        2 => I::Yoshida4,
        3 => I::ForestRuth8,
        4 => I::Yoshida4Kahan,
        5 => I::ForestRuth8Kahan,
        _ => return None,
    })
}

impl WorldStore {
    /// 指定根目录。
    pub fn new(root: impl Into<PathBuf>) -> Self {
        Self { root: root.into() }
    }

    /// 根目录。
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// 该世界快照的默认路径（确定性）。
    pub fn archive_path(&self, name: &str) -> Result<PathBuf> {
        if name.is_empty()
            || name.contains(['/', '\\'])
            || name.contains("..")
            || name.contains(['*', '?', ':', '"', '<', '>', '|'])
        {
            return Err(Error::new(
                ErrorKind::InvalidInput,
                "world archive name must be a plain file stem",
            ));
        }
        Ok(self.root.join(format!("{name}.{WORLD_ARCHIVE_EXT}")))
    }

    /// **写**到调用方给的**绝对路径**（目录不存在会自动创建）。
    pub fn save_archive_to(
        &self,
        path: &Path,
        archive: &WorldArchive,
    ) -> Result<WorldArchiveStats> {
        crate::domain_store::DomainStore::ensure_absolute(path)?;
        let bytes = encode_world(archive);
        write_atomically(path, &bytes)?;
        Ok(WorldArchiveStats { bytes: bytes.len() })
    }

    /// 从**绝对路径**读回。
    pub fn load_archive_from(&self, path: &Path) -> Result<WorldArchive> {
        crate::domain_store::DomainStore::ensure_absolute(path)?;
        decode_world(&fs::read(path)?)
    }

    /// 按名字写到根目录。
    pub fn save(&self, name: &str, archive: &WorldArchive) -> Result<WorldArchiveStats> {
        let path = self.archive_path(name)?;
        self.save_archive_to(&path, archive)
    }

    /// 按名字从根目录读回。
    pub fn load(&self, name: &str) -> Result<WorldArchive> {
        let path = self.archive_path(name)?;
        self.load_archive_from(&path)
    }
}

/// 原子写：同目录 `.tmp` + `rename`。
fn write_atomically(path: &Path, bytes: &[u8]) -> Result<()> {
    if let Some(dir) = path.parent()
        && !dir.as_os_str().is_empty()
    {
        fs::create_dir_all(dir)?;
    }
    let mut tmp_name = path
        .file_name()
        .map(|n| n.to_os_string())
        .unwrap_or_default();
    tmp_name.push(".tmp");
    let tmp = path.with_file_name(tmp_name);
    fs::write(&tmp, bytes)?;
    fs::rename(&tmp, path).inspect_err(|_| {
        let _ = fs::remove_file(&tmp);
    })
}

fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        hash ^= *b as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash
}

fn body_type_code(t: RigidBodyType) -> u8 {
    match t {
        RigidBodyType::Dynamic => 0,
        RigidBodyType::Fixed => 1,
        RigidBodyType::KinematicVelocityBased => 2,
        RigidBodyType::KinematicPositionBased => 3,
        RigidBodyType::SoftFrame => 4,
    }
}

fn body_type_from(code: u8) -> Option<RigidBodyType> {
    Some(match code {
        0 => RigidBodyType::Dynamic,
        1 => RigidBodyType::Fixed,
        2 => RigidBodyType::KinematicVelocityBased,
        3 => RigidBodyType::KinematicPositionBased,
        4 => RigidBodyType::SoftFrame,
        _ => return None,
    })
}

fn put_vec3(out: &mut Vec<u8>, v: Vector) {
    put_f64(out, v.x);
    put_f64(out, v.y);
    put_f64(out, v.z);
}

fn encode_world(a: &WorldArchive) -> Vec<u8> {
    let mut body = Vec::new();
    put_varint(&mut body, zigzag_i64(a.timestamp));

    // --- 配置 ---
    put_f64(&mut body, a.dt);
    put_vec3(&mut body, a.gravity);
    put_varint(&mut body, a.solver_iterations as u64);
    put_varint(&mut body, a.ccd_substeps as u64);
    put_f64(&mut body, a.n_body_softening_sq);
    body.push(a.integrator);
    put_varint(&mut body, a.verlet_substeps as u64);

    // --- 帧 ---
    let mut frames: Vec<&ArchivedFrame> = a.frames.iter().collect();
    frames.sort_by_key(|f| f.id.index());
    put_varint(&mut body, frames.len() as u64);
    let mut prev = 0u64;
    for f in frames {
        let cur = f.id.index() as u64;
        put_varint(&mut body, cur.saturating_sub(prev));
        prev = cur;
        put_varint(&mut body, f.parent.map_or(0, |p| p.index() as u64 + 1));
        put_varint(&mut body, f.level.map_or(0, |l| l.rank() as u64 + 1));

        let mut flags = 0u8;
        if f.origin != Offset::ZERO {
            flags |= F_ORIGIN;
        }
        if f.rotation != Rotation::IDENTITY {
            flags |= F_ROTATION;
        }
        if f.omega != Vector::ZERO {
            flags |= F_OMEGA;
        }
        if f.name.as_deref().is_some_and(|s| !s.is_empty()) {
            flags |= F_NAME;
        }
        if f.sector.is_some() {
            flags |= F_SECTOR;
        }
        if f.domain.is_some() {
            flags |= F_DOMAIN;
        }
        body.push(flags);
        if flags & F_ORIGIN != 0 {
            put_vec3(&mut body, f.origin.to_vector());
        }
        if flags & F_ROTATION != 0 {
            put_f64(&mut body, f.rotation.x);
            put_f64(&mut body, f.rotation.y);
            put_f64(&mut body, f.rotation.z);
            put_f64(&mut body, f.rotation.w);
        }
        if flags & F_OMEGA != 0 {
            put_vec3(&mut body, f.omega);
        }
        if let Some((idx, edge)) = &f.sector {
            put_i128(&mut body, idx.x);
            put_i128(&mut body, idx.y);
            put_i128(&mut body, idx.z);
            put_varint(&mut body, *edge as u64);
        }
        if let Some((bytes, edge)) = &f.domain {
            body.extend_from_slice(bytes);
            put_varint(&mut body, *edge as u64);
        }
        if let Some(name) = f.name.as_deref().filter(|s| !s.is_empty()) {
            put_str(&mut body, name);
        }
    }

    // --- 体 ---
    let mut bodies: Vec<&ArchivedBody> = a.bodies.iter().collect();
    bodies.sort_by_key(|b| b.handle.into_raw_parts());
    put_varint(&mut body, bodies.len() as u64);
    let mut prev_idx = 0u64;
    for b in bodies {
        let (idx, generation) = b.handle.into_raw_parts();
        let cur = idx as u64;
        put_varint(&mut body, cur.saturating_sub(prev_idx));
        prev_idx = cur;
        put_varint(&mut body, generation as u64);

        let mut flags = 0u8;
        if b.angular_velocity != Vector::ZERO {
            flags |= B_ANGVEL;
        }
        // 姿态（v3）。单位四元数的 `w == 1`、`x == y == z == 0`，所以绝大多数体
        // 不付这 32 字节。**必须存**：不存的话恢复出来的体一律「正立」，而刚体上
        // 的惯量是各向异性的，J2 力矩、光压面积、指向全都从错误姿态起算——
        // 这类错误不会让任何数值断言变红，只会让轨迹慢慢分叉。
        if b.rotation != Rotation::IDENTITY {
            flags |= B_ROTATION;
        }
        body.push(body_type_code(b.body_type));
        body.push(flags);
        // 定义
        put_f64(&mut body, b.mass);
        put_vec3(&mut body, b.principal_inertia);
        put_f64(&mut body, b.gravity_scale);
        put_f64(&mut body, b.linear_damping);
        put_f64(&mut body, b.angular_damping);
        put_vec3(&mut body, b.local_com);
        // 状态
        put_varint(&mut body, b.frame.map_or(0, |f| f.index() as u64 + 1));
        put_vec3(&mut body, b.position.to_vector());
        put_vec3(&mut body, b.velocity);
        if flags & B_ANGVEL != 0 {
            put_vec3(&mut body, b.angular_velocity);
        }
        if flags & B_ROTATION != 0 {
            put_quat(&mut body, b.rotation);
        }
    }

    // --- n-body 引力源 ---
    put_varint(&mut body, a.n_body.len() as u64);
    for n in &a.n_body {
        let (idx, generation) = n.handle.into_raw_parts();
        put_varint(&mut body, idx as u64);
        put_varint(&mut body, generation as u64);
        put_f64(&mut body, n.gm);
        put_varint(&mut body, n.points.len() as u64);
        for (offset, gm) in &n.points {
            put_vec3(&mut body, *offset);
            put_f64(&mut body, *gm);
        }
        put_f64(&mut body, n.bounding_radius);
        put_f64(&mut body, n.near_field_factor);
    }

    // --- 天体源 ---
    put_varint(&mut body, a.celestials.len() as u64);
    for c in &a.celestials {
        body.push(c.body_id);
        // 非太阳系天体：`body_id == CELESTIAL_ID_UNKNOWN`，紧随类别 + 名字。
        //
        // **判据只有 `body_id` 一个**，编解码因此严格对称：解码端看到
        // `CELESTIAL_ID_UNKNOWN` 就必须读类别 + 名字，否则一个字节都不多读。
        // 太阳系天体的写出格式与 v4 完全一致，所以 v4 档照旧可读。
        //
        // 缺名字的「无名天体」（宿主自己构造、两张静态表里都没有的体）写一个
        // 非法类别 `0xFF`：解码端会明确报 `celestial_body_kind` 损坏，而不是把
        // 后面的字节当成名字读出一堆垃圾。
        if c.body_id == CELESTIAL_ID_UNKNOWN {
            match (&c.body_kind, &c.body_name) {
                (Some(kind), Some(name)) => {
                    body.push(kind.code());
                    put_str(&mut body, name);
                }
                _ => body.push(0xFF),
            }
        }
        put_vec3(&mut body, c.position);
        put_varint(&mut body, c.frame.map_or(0, |f| f.index() as u64 + 1));
        put_varint(&mut body, c.max_sh_degree as u64);
        body.push(u8::from(c.enabled));
        body.push(c.j_zonal_n);
        for z in &c.j_zonal {
            put_f64(&mut body, *z);
        }
    }

    // --- 域注册表（含加载态）---
    put_varint(&mut body, a.domains.len() as u64);
    for d in &a.domains {
        put_varint(&mut body, d.frame.index() as u64);
        body.push(u8::from(d.loaded));
    }

    // --- 物理环境配置（v4 新增段）---
    put_vec3(&mut body, a.sun_position);
    put_varint(&mut body, a.central_body.map_or(0, |c| c as u64 + 1));
    body.push(u8::from(a.adaptive_substeps));
    put_f64(&mut body, a.adaptive_tolerance);
    body.push(a.relativistic_correction);

    // --- 共享 arena 容量（v2 新增段）---
    match a.arena {
        Some((bodies, commands)) => {
            body.push(1);
            put_varint(&mut body, bodies as u64);
            put_varint(&mut body, commands as u64);
        }
        None => body.push(0),
    }

    let mut out = Vec::with_capacity(body.len() + 15);
    out.extend_from_slice(&WORLD_ARCHIVE_MAGIC.to_le_bytes());
    out.extend_from_slice(&WORLD_ARCHIVE_VERSION.to_le_bytes());
    out.push(0);
    let at = out.len();
    out.extend_from_slice(&[0u8; 8]);
    out.extend_from_slice(&body);
    let sum = fnv1a64(&body);
    out[at..at + 8].copy_from_slice(&sum.to_le_bytes());
    out
}

fn corrupt(what: &'static str) -> Error {
    Error::new(ErrorKind::InvalidData, what)
}

/// 解码世界快照。任何结构性问题都返回 `InvalidData`（不 panic、不给半个世界）。
pub fn decode_world(bytes: &[u8]) -> Result<WorldArchive> {
    if bytes.len() < 15 {
        return Err(corrupt("world archive is truncated (header)"));
    }
    if u32::from_le_bytes(bytes[0..4].try_into().unwrap()) != WORLD_ARCHIVE_MAGIC {
        return Err(corrupt("not a world archive (bad magic)"));
    }
    let version = u16::from_le_bytes(bytes[4..6].try_into().unwrap());
    // 区间而不是等值：**新程序必须能读旧档**（新字段可缺省），旧程序读新档必须拒绝
    // （缺字段补不出来）。等值判断会让每次加字段都变成「旧档全废」。
    if !(WORLD_ARCHIVE_MIN_VERSION..=WORLD_ARCHIVE_VERSION).contains(&version) {
        return Err(corrupt("unsupported world archive version"));
    }
    let stored = u64::from_le_bytes(bytes[7..15].try_into().unwrap());
    let body = &bytes[15..];
    if fnv1a64(body) != stored {
        return Err(corrupt("world archive checksum mismatch"));
    }

    let mut pos = 0usize;
    macro_rules! take {
        ($what:literal) => {
            get_varint(body, &mut pos).ok_or_else(|| corrupt($what))?
        };
    }
    macro_rules! takef {
        ($what:literal) => {{
            let v = get_f64(body, &mut pos).ok_or_else(|| corrupt($what))?;
            // **每个 f64 都必须有限**：NaN 质量会让 `MassProperties` 变成
            // NaN，NaN 位置直接进物理。带帧体的 NaN 会被 `FrameScope` 拦
            // 下，但**不带帧**的体走 `set_translation`，一路无阻。
            if !v.is_finite() {
                return Err(corrupt($what));
            }
            v
        }};
    }
    macro_rules! takev3 {
        ($what:literal) => {{ Vector::new(takef!($what), takef!($what), takef!($what)) }};
    }
    let timestamp = unzigzag_i64(take!("timestamp"));
    let dt = takef!("dt");
    let gravity = takev3!("gravity");
    let solver_iterations =
        u32::try_from(take!("solver_iterations")).map_err(|_| corrupt("solver_iterations"))?;
    let ccd_substeps = u32::try_from(take!("ccd_substeps")).map_err(|_| corrupt("ccd_substeps"))?;
    let n_body_softening_sq = takef!("softening");
    let integrator = *body.get(pos).ok_or_else(|| corrupt("integrator"))?;
    pos += 1;
    let verlet_substeps =
        u32::try_from(take!("verlet_substeps")).map_err(|_| corrupt("verlet_substeps"))?;

    let frame_count = usize::try_from(take!("frame_count")).map_err(|_| corrupt("frame_count"))?;
    let mut frames = Vec::with_capacity(frame_count.min(4096));
    let mut id = 0u64;
    for _ in 0..frame_count {
        id = id
            .checked_add(take!("frame_id_delta"))
            .ok_or_else(|| corrupt("frame_id_delta"))?;
        let id = FrameId::from_index(u32::try_from(id).map_err(|_| corrupt("frame_id_delta"))?);
        let parent_raw = take!("frame_parent");
        let parent = if parent_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(parent_raw - 1).map_err(|_| corrupt("frame_parent"))?,
            ))
        };
        let level_raw = take!("frame_level");
        let level = if level_raw == 0 {
            None
        } else {
            Some(
                FrameLevel::from_rank(
                    u8::try_from(level_raw - 1).map_err(|_| corrupt("frame_level"))?,
                )
                .ok_or_else(|| corrupt("frame_level"))?,
            )
        };
        let flags = *body.get(pos).ok_or_else(|| corrupt("frame_flags"))?;
        pos += 1;
        if flags & !F_KNOWN != 0 {
            return Err(corrupt("unknown frame flag bits"));
        }
        let origin = if flags & F_ORIGIN != 0 {
            Offset::from_vector(takev3!("origin"))
        } else {
            Offset::ZERO
        };
        let rotation = if flags & F_ROTATION != 0 {
            Rotation::from_xyzw(
                takef!("rotation"),
                takef!("rotation"),
                takef!("rotation"),
                takef!("rotation"),
            )
        } else {
            Rotation::IDENTITY
        };
        let omega = if flags & F_OMEGA != 0 {
            takev3!("omega")
        } else {
            Vector::ZERO
        };
        let sector = if flags & F_SECTOR != 0 {
            let x = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.x"))?;
            let y = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.y"))?;
            let z = get_i128(body, &mut pos).ok_or_else(|| corrupt("sector.z"))?;
            let e =
                u32::try_from(take!("sector_edge_exp")).map_err(|_| corrupt("sector_edge_exp"))?;
            // 语义上界在**解码期**就查，不留给 set_sector：那个 setter 会返回
            // false，调用方若丢掉返回值就变成「静默丢身份」。在这里报
            // InvalidData 还能把问题定位到「文件坏在哪一段」。
            if e > crate::sector::MAX_EDGE_EXP {
                return Err(corrupt("sector_edge_exp out of range"));
            }
            let index = SectorIndex::new(x, y, z);
            if !index.is_representable() {
                return Err(corrupt("sector index is not representable"));
            }
            Some((index, e))
        } else {
            None
        };
        let domain = if flags & F_DOMAIN != 0 {
            let end = pos.checked_add(96).ok_or_else(|| corrupt("domain_index"))?;
            let mut idx = [0u8; 96];
            idx.copy_from_slice(body.get(pos..end).ok_or_else(|| corrupt("domain_index"))?);
            pos = end;
            let e =
                u32::try_from(take!("domain_edge_exp")).map_err(|_| corrupt("domain_edge_exp"))?;
            if e > crate::sector::MAX_EDGE_EXP {
                return Err(corrupt("domain_edge_exp out of range"));
            }
            Some((idx, e))
        } else {
            None
        };
        let name = if flags & F_NAME != 0 {
            Some(get_str(body, &mut pos).ok_or_else(|| corrupt("frame_name"))?)
        } else {
            None
        };
        frames.push(ArchivedFrame {
            id,
            parent,
            level,
            name,
            origin,
            rotation,
            omega,
            sector,
            domain,
        });
    }

    let body_count = usize::try_from(take!("body_count")).map_err(|_| corrupt("body_count"))?;
    let mut bodies = Vec::with_capacity(body_count.min(1 << 16));
    let mut idx = 0u64;
    for _ in 0..body_count {
        idx = idx
            .checked_add(take!("body_idx_delta"))
            .ok_or_else(|| corrupt("body_idx_delta"))?;
        let generation =
            u32::try_from(take!("body_generation")).map_err(|_| corrupt("body_generation"))?;
        let type_code = *body.get(pos).ok_or_else(|| corrupt("body_type"))?;
        pos += 1;
        let body_type = body_type_from(type_code).ok_or_else(|| corrupt("body_type"))?;
        let flags = *body.get(pos).ok_or_else(|| corrupt("body_flags"))?;
        pos += 1;
        if flags & !B_KNOWN != 0 {
            return Err(corrupt("unknown body flag bits"));
        }
        let mass = takef!("mass");
        let principal_inertia = takev3!("principal_inertia");
        let gravity_scale = takef!("gravity_scale");
        let linear_damping = takef!("linear_damping");
        let angular_damping = takef!("angular_damping");
        let local_com = takev3!("local_com");
        let frame_raw = take!("body_frame");
        let frame = if frame_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(frame_raw - 1).map_err(|_| corrupt("body_frame"))?,
            ))
        };
        let position = Position::from_vector(takev3!("position"));
        let velocity = takev3!("velocity");
        let angular_velocity = if flags & B_ANGVEL != 0 {
            takev3!("angular_velocity")
        } else {
            Vector::ZERO
        };
        // v3：姿态。旧档（v1/v2）没有这一位 → 单位四元数（正立），与当时的实际
        // 行为一致（那时确实没存，恢复出来就是正立）。
        let rotation = if flags & B_ROTATION != 0 {
            get_quat(body, &mut pos).ok_or_else(|| corrupt("rotation"))?
        } else {
            Rotation::IDENTITY
        };
        bodies.push(ArchivedBody {
            handle: RigidBodyHandle::from_raw_parts(
                u32::try_from(idx).map_err(|_| corrupt("body_idx_delta"))?,
                generation,
            ),
            body_type,
            mass,
            principal_inertia,
            gravity_scale,
            linear_damping,
            angular_damping,
            local_com,
            frame,
            position,
            velocity,
            angular_velocity,
            rotation,
        });
    }

    let nbody_count = usize::try_from(take!("nbody_count")).map_err(|_| corrupt("nbody_count"))?;
    let mut n_body = Vec::with_capacity(nbody_count.min(1 << 16));
    for _ in 0..nbody_count {
        let idx = u32::try_from(take!("nbody_idx")).map_err(|_| corrupt("nbody_idx"))?;
        let generation =
            u32::try_from(take!("nbody_generation")).map_err(|_| corrupt("nbody_generation"))?;
        let gm = takef!("nbody_gm");
        let point_count = usize::try_from(take!("nbody_point_count"))
            .map_err(|_| corrupt("nbody_point_count"))?;
        let mut points = Vec::with_capacity(point_count.min(1 << 16));
        for _ in 0..point_count {
            let offset = takev3!("nbody_point_offset");
            let point_gm = takef!("nbody_point_gm");
            points.push((offset, point_gm));
        }
        let bounding_radius = takef!("nbody_bounding_radius");
        let near_field_factor = takef!("nbody_near_field_factor");
        n_body.push(ArchivedNBody {
            handle: RigidBodyHandle::from_raw_parts(idx, generation),
            gm,
            points,
            bounding_radius,
            near_field_factor,
        });
    }

    let celestial_count =
        usize::try_from(take!("celestial_count")).map_err(|_| corrupt("celestial_count"))?;
    let mut celestials = Vec::with_capacity(celestial_count.min(1 << 12));
    for _ in 0..celestial_count {
        let body_id = *body.get(pos).ok_or_else(|| corrupt("celestial_body_id"))?;
        pos += 1;
        // 非太阳系天体：`CELESTIAL_ID_UNKNOWN` 后面跟类别 + 名字（见编码侧）。
        // 太阳系天体一个字节都不多读——这正是 v4 档仍可读的原因。
        let (body_kind, body_name) = if body_id == CELESTIAL_ID_UNKNOWN {
            let kind_code = *body
                .get(pos)
                .ok_or_else(|| corrupt("celestial_body_kind"))?;
            pos += 1;
            let kind = CelestialBodyKind::from_code(kind_code)
                .ok_or_else(|| corrupt("celestial_body_kind"))?;
            (
                Some(kind),
                Some(get_str(body, &mut pos).ok_or_else(|| corrupt("celestial_body_name"))?),
            )
        } else {
            (None, None)
        };
        let position = takev3!("celestial_position");
        let frame_raw = take!("celestial_frame");
        let frame = if frame_raw == 0 {
            None
        } else {
            Some(FrameId::from_index(
                u32::try_from(frame_raw - 1).map_err(|_| corrupt("celestial_frame"))?,
            ))
        };
        let max_sh_degree = u32::try_from(take!("celestial_max_sh_degree"))
            .map_err(|_| corrupt("celestial_max_sh_degree"))?;
        let enabled = match body.get(pos) {
            Some(0) => false,
            Some(1) => true,
            _ => return Err(corrupt("celestial_enabled")),
        };
        pos += 1;
        let j_zonal_n = *body
            .get(pos)
            .ok_or_else(|| corrupt("celestial_j_zonal_n"))?;
        pos += 1;
        if j_zonal_n as usize > crate::gravity::MAX_ZONAL {
            return Err(corrupt("celestial_j_zonal_n"));
        }
        let mut j_zonal = [0.0f64; crate::gravity::MAX_ZONAL];
        for z in j_zonal.iter_mut() {
            *z = takef!("celestial_j_zonal");
        }
        celestials.push(ArchivedCelestial {
            body_id,
            body_kind,
            body_name,
            position,
            frame,
            max_sh_degree,
            enabled,
            j_zonal,
            j_zonal_n,
        });
    }

    let domain_count =
        usize::try_from(take!("domain_count")).map_err(|_| corrupt("domain_count"))?;
    let mut domains = Vec::with_capacity(domain_count.min(4096));
    for _ in 0..domain_count {
        let frame_raw = take!("domain_frame");
        let loaded = match body.get(pos) {
            Some(0) => false,
            Some(1) => true,
            _ => return Err(corrupt("domain_loaded")),
        };
        pos += 1;
        domains.push(ArchivedDomainSlot {
            frame: FrameId::from_index(
                u32::try_from(frame_raw).map_err(|_| corrupt("domain_frame"))?,
            ),
            loaded,
        });
    }

    // --- 物理环境配置（v4+）---
    // 只按**版本号**读，不靠「还有没有字节」：v5 会在这前后再加段，靠长度猜会猜错。
    let (sun_position, central_body, adaptive_substeps, adaptive_tolerance, relativistic) =
        if version >= 4 {
            let sun = takev3!("sun_position");
            let cb = match take!("central_body") {
                0 => None,
                n => Some(u8::try_from(n - 1).map_err(|_| corrupt("central_body"))?),
            };
            let adaptive = match body.get(pos) {
                Some(0) => false,
                Some(1) => true,
                _ => return Err(corrupt("adaptive_substeps")),
            };
            pos += 1;
            let tol = takef!("adaptive_tolerance");
            let rel = *body.get(pos).ok_or_else(|| corrupt("relativistic"))?;
            pos += 1;
            (sun, cb, adaptive, tol, rel)
        } else {
            (Vector::ZERO, None, false, 1e-9, 0u8)
        };

    // --- 共享 arena 容量（v2+）---
    // v1 档没有这一段，所以 pos 到这里正好等于 body.len()；用版本判断而不是
    // 「还有没有字节」，是因为将来 v3 会在这后面再加一段——靠长度猜会猜错。
    let arena = if version >= 2 {
        match body.get(pos) {
            Some(0) => {
                pos += 1;
                None
            }
            Some(1) => {
                pos += 1;
                let bodies = u32::try_from(take!("arena_max_bodies"))
                    .map_err(|_| corrupt("arena_max_bodies"))?;
                let commands = u32::try_from(take!("arena_max_commands"))
                    .map_err(|_| corrupt("arena_max_commands"))?;
                Some((bodies, commands))
            }
            _ => return Err(corrupt("arena flag")),
        }
    } else {
        None
    };

    if pos != body.len() {
        return Err(corrupt("trailing bytes after world archive body"));
    }

    Ok(WorldArchive {
        timestamp,
        dt,
        gravity,
        solver_iterations,
        ccd_substeps,
        n_body_softening_sq,
        integrator,
        verlet_substeps,
        frames,
        bodies,
        n_body,
        celestials,
        domains,
        arena,
        sun_position,
        central_body,
        adaptive_substeps,
        adaptive_tolerance,
        relativistic_correction: relativistic,
    })
}
/// RelativisticCorrection 的**稳定序号**（同积分器的理由：不用 `as u8，
/// 因为 enum 判别值是声明顺序，中间插一个变体就会让旧档读成错的修正阶数）。
pub fn relativistic_code(r: crate::world::RelativisticCorrection) -> u8 {
    use crate::world::RelativisticCorrection as R;
    match r {
        R::None => 0,
        R::OnePN => 1,
        R::TwoPN => 2,
        R::Full => 3,
    }
}

/// 稳定序号 → RelativisticCorrection。未知返回 None（不猜默认值）。
pub fn relativistic_from_code(code: u8) -> Option<crate::world::RelativisticCorrection> {
    use crate::world::RelativisticCorrection as R;
    Some(match code {
        0 => R::None,
        1 => R::OnePN,
        2 => R::TwoPN,
        3 => R::Full,
        _ => return None,
    })
}
