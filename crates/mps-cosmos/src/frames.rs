//! 参考系图（P1）：多尺度世界的第一块（[ADR-0049]）。
//!
//! 现状是**单世界系 + 浮动原点**：`CosmosWorld::recenter` 把全世界平移，
//! 让所有对象都待在一个 f64 能表示好的区间里。它治的是「整个场景离原点太远」，
//! 治不了「场景本身跨度太大」——`1e6 m` 的飞船和 `1e26 m` 的星系在同一个
//! 世界系里，`recenter` 只是把它们一起平移，间距不变，远处那个体仍然只有
//! `2.2e10 m` 的分辨率。
//!
//! 本模块给的是另一条轴：**坐标属于某个参考系**，每级偏移都是小量，于是每个
//! 尺度上都能保住 ~1e-16 的**相对**精度，而不需要更宽的浮点。链式变换是唯一的
//! 跨尺度通道，链深度有硬上限（[`MAX_FRAME_DEPTH`]），防止舍入无界累积。
//!
//! # 变换约定
//!
//! 每帧记录「本帧原点在父帧坐标里的位移」`origin` 与「本帧姿态相对父帧的旋转」
//! `rotation`（可选）。一个点的坐标在父帧里是：
//!
//! ```text
//! p_parent = origin + rotation * p_frame
//! ```
//!
//! 因此从子到根是逐级「转 + 移」，从根到子是逐级「移 + 反转」。
//! 恒等旋转 + 2 的幂偏移时，整条链的往返是**逐位精确**的（加法可逆），
//! 守门测试用这个性质证明「链式变换本身不引入误差」。
//!
//! # 本模块**不**做的事
//!
//! - 不碰 `CosmosWorld`、不走 rapier、不加 C ABI（P1 是纯数学 + 图，零 ABI 成本）；
//! - 不做时间演化：帧偏移在 P1 里是常量。历元/线性漂移留给 P2（解析传播）；
//! - 不判断「两个体是否真的接触」：只提供 [`FrameGraph::can_interact`] 的
//!   **层级**闸门（同系祖先关系才允许），空间近场判据仍由调用方算。
//!
//! [ADR-0049]: ../../../docs/adr/0049-reference-frame-graph.md

use crate::offset::{Offset, Position};
use crate::sector::{SectorIndex, SectorLattice};
use rapier3d::prelude::{Rotation, Vector};

/// 从根到叶的最大跳数（根帧深度 = 0）。
///
/// 每跳引入约 1 ulp 的相对舍入，深度越大误差越大；3 跳（4 层）已经够表达
/// 标准层级（[ADR-0054]）：cosmos 的坐标系沿这条链下降，一次一级尺度。
///
/// ```text
/// 宇宙 → 星系 → 星域 → 多星标定点 → 恒星 → 行星 → 卫星
/// ```
///
/// # 为什么要有这个枚举
///
/// 深度上限只是一个数，它挡不住「把一个卫星帧直接挂在宇宙根下」——那种图在
/// 数值上是合法的（坐标照样能换算），但它**丢掉了几何意义**：跨尺度换算会绕开
/// 应有的公共祖先，于是又回到「两个 `1e26` 相减」的老问题。层级让这种错误在
/// `add_child` 时就被拒掉，而不是等某条轨迹悄悄偏了才被发现。
///
/// 校验只有一条规则：**子帧的层级必须严格深于父帧**。允许跳级（行星直接挂在
/// 恒星下），不允许反序（卫星是行星的父帧）。
///
/// 多恒星用 [`FrameLevel::Barycenter`] 做标定点：两颗以上恒星的公共质心作为一个
/// 参考点，各恒星帧挂在它下面。这样「恒星 A 与恒星 B 谁在绕谁」不必回答——
/// 两者都相对同一个点标定。
///
/// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum FrameLevel {
    /// 宇宙（惯性参考的顶层）。
    Universe = 0,
    /// 星系。
    Galaxy = 1,
    /// 星域（星系内的一块）。
    Sector = 2,
    /// **多恒星标定点**：若干恒星的公共质心，恒星帧挂在它下面。
    Barycenter = 3,
    /// 恒星（含单星系统）。
    Star = 4,
    /// 行星。
    Planet = 5,
    /// 卫星。
    Satellite = 6,
}

impl FrameLevel {
    /// 层级序号（越大越细）。校验只用序号比较。
    #[inline]
    pub fn rank(self) -> u8 {
        self as u8
    }

    /// 从序号复原（越界返回 `None`）。
    #[inline]
    pub fn from_rank(rank: u8) -> Option<Self> {
        Some(match rank {
            0 => Self::Universe,
            1 => Self::Galaxy,
            2 => Self::Sector,
            3 => Self::Barycenter,
            4 => Self::Star,
            5 => Self::Planet,
            6 => Self::Satellite,
            _ => return None,
        })
    }

    /// `self` 能否做 `child` 的父帧：子层级必须严格更深。
    #[inline]
    pub fn can_parent(self, child: Self) -> bool {
        child.rank() > self.rank()
    }
}

/// 参考系链的**深度预算**（[ADR-0054]）。
///
/// `6` 正好是「宇宙(0) → 星系(1) → 星域(2) → 标定点(3) → 恒星(4) → 行星(5) →
/// 卫星(6)」这条完整链的长度，不留冗余：更深的链该用解析传播，而不是继续叠
/// 坐标系。
///
/// # 深度本身不再吃精度，但**根帧视图**会
///
/// 深度不会直接腐蚀动力学：力评估走**最近公共祖先**（[`Frame::separation`] 同一
/// 口径），每一级只在自己那一级的尺度上做加减。真正随深度变差的是
/// [`FrameGraph::origin_in_root`] / [`FrameGraph::position_in_root`] 这条**缓存
/// 视图**：它沿链累加，每次加法都在当前量级上舍入，6 级之后根帧误差可达几倍
/// ulp（`1e26` 处约 `1e11 m`）。
///
/// 所以规则是硬的：**根帧视图只给宿主看，绝不进力评估**。哪一天有人拿
/// `translation` 去算引力，深度就是错的；这也是 [ADR-0050] 把帧内坐标定为权威值
/// 的原因。
///
/// [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
pub const MAX_FRAME_DEPTH: u32 = 6;

/// 参考系句柄。由 [`FrameGraph`] 分配，删除后不复用（本模块不提供删除）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FrameId(u32);

impl FrameId {
    /// 数组下标形态的编号（诊断/序列化用）。
    #[inline]
    pub fn index(self) -> u32 {
        self.0
    }

    /// 由下标复原句柄。
    ///
    /// 只给 **C ABI / JNI 边界**用：宿主手里是 `u32`（`0` 当失败哨兵，所以线上
    /// 传的是 `index + 1`）。正常 Rust 代码应当传递 [`FrameId`] 本身——本函数
    /// 不做存在性检查，伪造的下标会得到 `UnknownFrame`（查询时才会暴露）。
    #[inline]
    pub fn from_index(index: u32) -> Self {
        Self(index)
    }
}

/// 参考系：一个原点 + 一个可选姿态，都相对父帧。
///
/// 它只描述**坐标怎么换**，不描述物理。「世界坐标」只是根帧坐标的一个特例。
///
/// # 旋转帧（[ADR-0051]）
///
/// `rotation` 非 `None` 时本帧相对父帧带姿态，且**随时间转动**：角速度向量
/// `angular_velocity` 以父帧度量、方向沿转轴。带帧体的动力学因此多两项惯性力
/// （见 [`crate::frame_scope::FrameLocalState`] 与
/// [`crate::frame_scope::FrameScope::inertial_acceleration`]）。
///
/// 姿态本身用 `rotation` 存**当前**值，`step` 时按 `angular_velocity · dt`
/// 前进（`advance_rotation`）。这样帧姿态与刚体位姿走同一条时间线，重演只要
/// 复现同样的 `dt` 序列就能逐位对齐。
///
/// [ADR-0051]: ../../../docs/adr/0051-rotating-frame-dynamics.md
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    id: FrameId,
    parent: Option<FrameId>,
    origin: Offset,
    rotation: Option<Rotation>,
    angular_velocity: Vector,
    level: Option<FrameLevel>,
    /// 星域帧的**整数格点索引 + 边长指数**（[ADR-0055]）；非星域帧为 `None`。
    ///
    /// 存了两件事而不是只存索引：`edge_exp` 让帧**自描述**——回放/校验时不必
    /// 去问外部「这个星域用的是多大的格」，也不会因为换了格参数而静默错位。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    sector: Option<(SectorIndex, u32)>,
}

impl Frame {
    /// 本帧句柄。
    #[inline]
    pub fn id(&self) -> FrameId {
        self.id
    }

    /// 父帧；根帧为 `None`。
    #[inline]
    pub fn parent(&self) -> Option<FrameId> {
        self.parent
    }

    /// 本帧原点在父帧坐标里的位移。
    #[inline]
    pub fn origin(&self) -> Offset {
        self.origin
    }

    /// 本帧姿态相对父帧的旋转；`None` 等价于恒等。
    #[inline]
    pub fn rotation(&self) -> Rotation {
        self.rotation.unwrap_or(Rotation::IDENTITY)
    }

    /// 是否带**显式**姿态（旋转帧，例如行星固连系）。
    ///
    /// 注意：带姿态但 `angular_velocity` 为零是「转到某个角度后停住」——那是
    /// 静态旋转帧，动力学上等价于无旋转（只是坐标轴不一样）。
    #[inline]
    pub fn is_rotating(&self) -> bool {
        self.rotation.is_some()
    }

    /// 本帧相对父帧的角速度（父帧度量，rad/s）。
    ///
    /// 只有它为**非零**时才有科氏/离心项；`rotation` 只是当前角度。
    #[inline]
    pub fn angular_velocity(&self) -> Vector {
        self.angular_velocity
    }

    /// 是否是**转动**帧（角速度非零）——这才是需要惯性力的情形。
    #[inline]
    pub fn is_spinning(&self) -> bool {
        self.angular_velocity != Vector::ZERO
    }

    /// 本帧的标准层级；`None` = 未标注（用 `add_child` 建的老帧）。
    ///
    /// 用 `Option` 而不是默认值：`add_child` 的调用方（测试、手工搭图）本来就没
    /// 声明层级，硬塞一个默认值会让「有没有声明过」这件事消失——而层级校验的
    /// 价值正在于**声明**。
    #[inline]
    pub fn level(&self) -> Option<FrameLevel> {
        self.level
    }

    /// 星域帧的**整数格点索引 + 边长指数**（[ADR-0055]）；非星域帧为 `None`。
    ///
    /// 星域是均匀 i64 格点：索引精确、原点精确、相邻换算精确。查到索引就是查到
    /// 了「这个点在哪个星域」的唯一答案——**没有边界抖动**，这正是用整数而不是
    /// 浮点偏移的理由。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    #[inline]
    pub fn sector(&self) -> Option<(SectorIndex, u32)> {
        self.sector
    }
}

/// 参考系图的操作错误。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// `add_child` 的父帧不存在。
    UnknownParent,
    /// 查询的帧不存在（句柄伪造/已被丢弃）。
    UnknownFrame,
    /// 链深度超过 [`MAX_FRAME_DEPTH`]。
    DepthExceeded,
    /// 两个帧不在同一棵树上，没有合法的公共坐标。
    DifferentRoot,
    /// 帧偏移含 `NaN`/`Inf`，或角速度非有限。
    NonFiniteOrigin,
    /// 该帧带姿态但**角速度为零**以外的情形：本 crate 尚未实现科氏/离心项。
    ///
    /// [ADR-0051] 起这条**不再由 `assign` 触发**——转动帧已经能承载动力学，
    /// 惯性力在 `FrameScope::inertial_acceleration` 里算。保留变体是因为 C ABI
    /// 的 `COSMOS_FRAME_ROTATING` 码要向后兼容（旧宿主可能按它做分支），
    /// 只在帧图本身不自洽（角速度非有限）时返回。
    ///
    /// [ADR-0051]: ../../../docs/adr/0051-rotating-frame-dynamics.md
    RotatingFrameNotSupported,
    /// 当前积分模式不支持帧作用域。
    ///
    /// `RapierForce` 路径把力交给 rapier 的 semi-implicit Euler，积分发生在
    /// `translation`（根帧）里，帧内精度无处安放。见 [`crate::frame_scope`]
    /// 文档第 2 条。
    UnsupportedIntegrationMode,
    /// 祖先帧也在转动：两级嵌套转动的伪力需要逐跳坐标变换，本 crate 没有实现。
    ///
    /// 近似（把各级角速度直接相加）在**共轴**时恰好正确、非共轴时静默算错，
    /// 所以显式拒绝。见 [`FrameGraph::check_single_level_rotation`] 与
    /// [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md)。
    NestedRotationNotSupported,
    /// 层级反序：子帧的 [`FrameLevel`] 没有严格深于父帧（[ADR-0054]）。
    ///
    /// 这种图数值上能换算，但会绕开应有的公共祖先，把跨尺度换算推回
    /// 「两个 `1e26` 相减」——所以拒在建图时，而不是等某条轨迹悄悄偏了才发现。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    LevelOutOfOrder {
        /// 父帧声明的层级。
        parent: FrameLevel,
        /// 申请的（并不更深的）子帧层级。
        child: FrameLevel,
    },
    /// 星域格点索引超出 `2^52`（[ADR-0055]）：原点不再精确可表示。
    ///
    /// 星域之外的空间该由星系帧直接承载，而不是硬塞进星域——一旦索引越过
    /// `2^52`，`index as f64` 开始丢位，「相邻星域间距恒等于边长」这条精确性
    /// 随之失效。拒绝比返回一个近似原点好。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    SectorIndexOutOfRange,
}

/// 一棵参考系树（森林：允许多个根）。
///
/// 句柄按下标分配，`Vec` 保证 `O(1)` 取帧；不提供删除，所以句柄不会失效
/// ——这是刻意的：句柄复用会让缓存/录制里的旧帧冒充新帧
/// （[ADR-0045](../../../docs/adr/0045-lazy-shared-exact-values.md) 的同一条教训）。
#[derive(Clone, Debug, Default)]
pub struct FrameGraph {
    frames: Vec<Option<Frame>>,
}

impl FrameGraph {
    /// 空图（没有根，也没有坐标可言）。
    pub fn new() -> Self {
        Self { frames: Vec::new() }
    }

    /// 已分配的帧数（含已丢弃的槽，当前不提供丢弃所以等于有效帧数）。
    pub fn len(&self) -> usize {
        self.frames.iter().filter(|f| f.is_some()).count()
    }

    /// 是否还没有任何帧。
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// 新建一个根帧（原点在根坐标里就是 `ZERO`，姿态恒等）。
    ///
    /// 多根是合法的：两个互不相关的星系各自一棵树。跨树求坐标会得到
    /// [`FrameError::DifferentRoot`]——这正是「它们之间没有共同参考系」的表达。
    pub fn add_root(&mut self) -> FrameId {
        let id = FrameId(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: None,
            origin: Offset::ZERO,
            rotation: None,
            angular_velocity: Vector::ZERO,
            level: None,
            sector: None,
        }));
        id
    }

    /// 新建一个**带层级**的根帧（标准链的顶层，通常是宇宙或星系）。
    ///
    /// 见 [ADR-0054](../../../docs/adr/0054-cosmos-frame-hierarchy.md)。
    pub fn add_root_leveled(&mut self, level: FrameLevel) -> FrameId {
        let id = self.add_root();
        if let Some(slot) = self.frames.get_mut(id.0 as usize).and_then(|f| f.as_mut()) {
            slot.level = Some(level);
        }
        id
    }

    /// 在 `parent` 下新建一帧，原点相对父帧偏移 `origin`（可选姿态 `rotation`）。
    ///
    /// 深度限制：`depth(parent) + 1 > MAX_FRAME_DEPTH` 时返回
    /// [`FrameError::DepthExceeded`]；`origin` 非有限时返回
    /// [`FrameError::NonFiniteOrigin`]。
    ///
    /// 角速度为零：静态帧。要转动帧用 [`Self::add_child_spinning`]。
    /// **不声明层级**——这条是给老调用方的通用入口；标准链用
    /// [`Self::add_child_leveled`]。
    pub fn add_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, Vector::ZERO, None, None)
    }

    /// 在 `parent` 下新建一个**转动**帧：姿态 `rotation`、角速度
    /// `angular_velocity`（父帧度量，rad/s）。
    ///
    /// 行星固连系就是这一种：`rotation` 是当前历元的姿态，
    /// `angular_velocity = (0, 0, rotation_rate)`，`step` 每步推进姿态。
    /// 住进这种帧的体会拿到科氏力与离心力（[ADR-0051]）。
    ///
    /// [ADR-0051]: ../../../docs/adr/0051-rotating-frame-dynamics.md
    pub fn add_child_spinning(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, angular_velocity, None, None)
    }

    /// 按**标准层级**在 `parent` 下建帧，并校验层级单调（[ADR-0054]）。
    ///
    /// 父帧已声明层级且 `parent.level.can_parent(child)` 为假时返回
    /// [`FrameError::LevelOutOfOrder`]。父帧未声明层级时无法校验，按允许处理
    /// （老图没有层级信息，拒它反而破坏兼容）。
    ///
    /// `origin` / `rotation` / `angular_velocity` 语义与 [`Self::add_child_spinning`]
    /// 相同。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    pub fn add_child_leveled(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: FrameLevel,
    ) -> Result<FrameId, FrameError> {
        let parent_level = self.frame(parent).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && !pl.can_parent(level)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: level,
            });
        }
        self.push_child(
            parent,
            origin,
            rotation,
            angular_velocity,
            Some(level),
            None,
        )
    }

    /// 在星系帧 `galaxy` 下建一个**星域**帧，原点由 i64 格点算出（[ADR-0055]）。
    ///
    /// 这是星域的唯一合法建法：原点**不能**由调用方随便给。星域是均匀格点，
    /// `origin = index × 2^edge_exp` 精确可表示、相邻星域间距恒等于边长——这两条
    /// 精确性正是「用整数而不是浮点偏移」的全部理由。允许自由偏移就等于把它们
    /// 丢掉。
    ///
    /// 拒绝：`galaxy` 不存在或层级不允许（星域必须在 `FrameLevel::Sector` 之上）、
    /// 索引超出 `2^52`（原点不再精确）、索引/原点的换算失败。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    pub fn add_sector(
        &mut self,
        galaxy: FrameId,
        lattice: SectorLattice,
        index: SectorIndex,
    ) -> Result<FrameId, FrameError> {
        let origin = lattice
            .origin_of(index)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        let parent_level = self.frame(galaxy).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && !pl.can_parent(FrameLevel::Sector)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: FrameLevel::Sector,
            });
        }
        self.push_child(
            galaxy,
            origin,
            None,
            Vector::ZERO,
            Some(FrameLevel::Sector),
            Some((index, lattice.edge_exp())),
        )
    }

    /// 一个**星系坐标**点属于哪个星域——按该图里已有的星域帧的格点参数查。
    ///
    /// 用法与语义：星域划分必须全局一致（同一星系只会用一种边长），所以这里取
    /// **任一**星域帧的 `edge_exp`；图里还没有星域帧时返回 `None`（没有划分，
    /// 无从谈归属）。用 `SectorLattice::index_of` 做精确除法，**不是**近似。
    pub fn sector_of(&self, galaxy_local: Position) -> Option<SectorIndex> {
        let edge_exp = self
            .frames
            .iter()
            .flatten()
            .find_map(|f| f.sector.map(|(_, e)| e))?;
        SectorLattice::new(edge_exp)?.index_of(galaxy_local)
    }

    fn push_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: Option<FrameLevel>,
        sector: Option<(SectorIndex, u32)>,
    ) -> Result<FrameId, FrameError> {
        if !origin.is_finite()
            || !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return Err(FrameError::NonFiniteOrigin);
        }
        let depth = self.depth(parent)?;
        if depth + 1 > MAX_FRAME_DEPTH {
            return Err(FrameError::DepthExceeded);
        }
        let id = FrameId(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: Some(parent),
            origin,
            rotation,
            angular_velocity,
            level,
            sector,
        }));
        Ok(id)
    }

    /// 设置某帧的角速度（`0` = 停止转动）。
    pub fn set_angular_velocity(&mut self, id: FrameId, angular_velocity: Vector) -> bool {
        let Some(slot) = self.frames.get_mut(id.0 as usize).and_then(|f| f.as_mut()) else {
            return false;
        };
        if !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return false;
        }
        slot.angular_velocity = angular_velocity;
        true
    }

    /// 设置某帧的星域区块元数据（回放用，[ADR-0055]）。
    ///
    /// 回放必须能还原它：区块索引是**权威元数据**（`Frame::sector()`），不是从原点
    /// 反推出来的派生量。虽然 `origin = index × 2^k` 可逆，但「这帧是不是区块」
    /// 这个判断在反推时没有依据——所以录制把它记下来，这里写回去。
    ///
    /// 返回 `false`：帧不存在、`edge_exp > 1023`、或索引超出精确半径
    /// （`SectorIndexOutOfRange` 的同一判据，不在这里放宽）。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    pub fn set_sector(&mut self, id: FrameId, index: SectorIndex, edge_exp: u32) -> bool {
        if edge_exp > 1023 || !index.is_representable() {
            return false;
        }
        let Some(slot) = self.frames.get_mut(id.0 as usize).and_then(|f| f.as_mut()) else {
            return false;
        };
        slot.sector = Some((index, edge_exp));
        true
    }

    /// 设置某帧相对父帧的姿态。
    ///
    /// 恒等姿态存成 `None`（而不是 `Some(IDENTITY)`）：`is_rotating()` 才能继续
    /// 表示「这帧有没有非平凡姿态」，旋转合成也少一次无意义的四元数乘法。
    pub fn set_rotation(&mut self, id: FrameId, rotation: Rotation) -> bool {
        let Some(slot) = self.frames.get_mut(id.0 as usize).and_then(|f| f.as_mut()) else {
            return false;
        };
        slot.rotation = if rotation == Rotation::IDENTITY {
            None
        } else {
            Some(rotation)
        };
        true
    }

    /// 设置某帧相对父帧的原点。
    ///
    /// 回放（[ADR-0053]）需要它：恢复必须是「把状态设成录制值」，不能只在帧缺失时
    /// 新建——已存在的帧停在旧姿态上，续跑就会从错误角度出发。
    ///
    /// [ADR-0053]: ../../../docs/adr/0053-frame-replay-driver.md
    pub fn set_origin(&mut self, id: FrameId, origin: Offset) -> bool {
        if !origin.is_finite() {
            return false;
        }
        let Some(slot) = self.frames.get_mut(id.0 as usize).and_then(|f| f.as_mut()) else {
            return false;
        };
        slot.origin = origin;
        true
    }

    /// 按各自角速度把**所有帧的姿态**前进 `dt`（一次 `step` 一次）。
    ///
    /// 只在 `angular_velocity` 非零的帧上做，且**逐帧独立**：姿态是相对父帧的，
    /// 父帧转动不会自动带动子帧的 `rotation`（子帧若要与父帧共转，给子帧同样的
    /// 角速度——这让「行星固连系随行星转」与「卫星惯性系不随行星转」两种配置
    /// 都能表达）。
    ///
    /// 确定性：`Rotation::from_scaled_axis(ω·dt) * r` 是纯函数，同样的 `dt` 序列
    /// 给出逐位相同的姿态序列——重演只要复现 `dt` 就能对齐（[ADR-0051]）。
    ///
    /// [ADR-0051]: ../../../docs/adr/0051-rotating-frame-dynamics.md
    pub fn advance_rotations(&mut self, dt: f64) {
        if !dt.is_finite() || dt == 0.0 {
            return;
        }
        for slot in self.frames.iter_mut().flatten() {
            if slot.angular_velocity == Vector::ZERO {
                continue;
            }
            let delta = Rotation::from_scaled_axis(slot.angular_velocity * dt);
            slot.rotation = Some(delta * slot.rotation());
        }
    }

    /// 检查本帧能否承载**转动帧动力学**：自身可以转，但祖先不得转动。
    ///
    /// # 为什么祖先不能转
    ///
    /// 一级转动帧的伪力是标准形式：
    ///
    /// ```text
    /// a_rot = a_inertial − 2ω×v − ω×(ω×r)
    /// ```
    ///
    /// 两级嵌套转动时，`a_inertial` 本身要先从惯性系变换到中间帧，`ω` 变成
    /// 「各级角速度按姿态逐跳合成」的向量，`r` 也要变换——公式仍是同一组，
    /// 但三项全都换了坐标系，而本 crate 目前没有逐跳变换的实现。
    ///
    /// 所以**显式拒绝**而不是近似：近似会在非共轴时静默算错（共轴时恰好对，
    /// 那才是最难发现的 bug）。行星固连系（行星绕自身轴转、恒星系不转）是
    /// 单级，正是本阶段要覆盖的情形。
    ///
    /// 见 [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md)。
    pub fn check_single_level_rotation(&self, id: FrameId) -> Result<Vector, FrameError> {
        let f = *self.frame(id).ok_or(FrameError::UnknownFrame)?;
        let mut cur = f;
        while let Some(parent_id) = cur.parent {
            let parent = *self.frame(parent_id).ok_or(FrameError::UnknownFrame)?;
            if parent.is_spinning() {
                return Err(FrameError::NestedRotationNotSupported);
            }
            cur = parent;
        }
        Ok(f.angular_velocity)
    }

    /// 取帧描述。
    pub fn frame(&self, id: FrameId) -> Option<&Frame> {
        self.frames.get(id.0 as usize).and_then(|f| f.as_ref())
    }

    /// 帧的深度（根 = 0）。
    pub fn depth(&self, id: FrameId) -> Result<u32, FrameError> {
        let mut depth = 0u32;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(depth),
                Some(parent) => {
                    depth += 1;
                    if depth > MAX_FRAME_DEPTH {
                        // 图本身不可能构造出这种形状（add_child 会拒），
                        // 出现即说明内部不一致，按深度错误上报而不是死循环。
                        return Err(FrameError::DepthExceeded);
                    }
                    cur = parent;
                }
            }
        }
    }

    /// 所属根帧。
    pub fn root_of(&self, id: FrameId) -> Result<FrameId, FrameError> {
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(f.id),
                Some(parent) => cur = parent,
            }
        }
    }

    /// `a` 是否为 `b` 的祖先（含相等）。
    pub fn is_ancestor(&self, a: FrameId, b: FrameId) -> bool {
        let mut cur = b;
        loop {
            let Some(f) = self.frame(cur) else {
                return false;
            };
            if f.id == a {
                return true;
            }
            match f.parent {
                None => return false,
                Some(parent) => cur = parent,
            }
        }
    }

    /// 层级闸门：两个帧是否允许直接计算相互作用。
    ///
    /// 规则是**祖先关系**（或同帧）：一条链上相邻的尺度共享同一片空间，可以做
    /// 近场/远场计算；兄弟树（两个不同星系、两颗不同恒星）之间没有天然公共
    /// 参考系，必须先显式建立桥接帧，否则不做。
    ///
    /// 这只是**层级**闸门，不回答「距离多远」——空间判据（近场阈值、软化半径）
    /// 仍由调用方按各自物理决定。
    pub fn can_interact(&self, a: FrameId, b: FrameId) -> bool {
        self.is_ancestor(a, b) || self.is_ancestor(b, a)
    }

    /// 本帧姿态相对根帧的旋转（逐级相乘）。
    pub fn rotation_in_root(&self, id: FrameId) -> Result<Rotation, FrameError> {
        // 先收集从帧到根的路径，再从根往叶乘，保持与 `position_in_root` 同序。
        let mut path = Vec::with_capacity(MAX_FRAME_DEPTH as usize + 1);
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f.rotation());
            match f.parent {
                None => break,
                Some(parent) => cur = parent,
            }
        }
        let mut rot = Rotation::IDENTITY;
        for r in path.into_iter().rev() {
            rot *= r;
        }
        Ok(rot)
    }

    /// 把子帧里的坐标换到根帧。
    pub fn position_in_root(&self, id: FrameId, local: Position) -> Result<Position, FrameError> {
        if !local.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let mut pos = local;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let rotated = Position::from_vector(f.rotation() * pos.to_vector());
            match f.parent {
                None => return Ok(rotated),
                Some(parent) => {
                    pos = rotated + f.origin;
                    cur = parent;
                }
            }
        }
    }

    /// 本帧原点在**根帧**坐标里的位置（即 `position_in_root(id, ORIGIN)`）。
    ///
    /// 无旋转链上它就是各级 `origin` 之和。带帧体的积分用它把根帧里的天体/n-body
    /// 源搬进本帧坐标：`p_frame = p_root - origin_in_root`（无旋转时不必转）。
    ///
    /// 见 [`crate::frame_scope`]：只有无旋转帧能承载动力学，所以这里对承载方
    /// 永远是纯平移，误差就是一次减法。
    pub fn origin_in_root(&self, id: FrameId) -> Result<Position, FrameError> {
        self.position_in_root(id, Position::ORIGIN)
    }

    /// 把每个帧的原点整体平移 `offset`（父帧坐标里）。
    ///
    /// `CosmosWorld::recenter` 用它保持「浮动原点平移」与帧作用域自洽：帧内
    /// 坐标是权威值、不随世界平移变动，所以平移必须落在**帧原点**上。
    /// 帧内坐标保持不变正是本设计的要点——一次减法挪坐标系，不动动力学状态。
    pub fn translate_all(&mut self, offset: Offset) {
        for slot in self.frames.iter_mut().flatten() {
            slot.origin += offset;
        }
    }

    /// 设 `id` 帧的原点为若干质量点的**质量加权质心**（多恒星标定点，[ADR-0054]）。
    ///
    /// `members` 是 `(在 `id` 的父帧里表达的坐标, 质量)`。新原点取
    ///
    /// ```text
    /// origin = Σ mᵢ·rᵢ / Σ mᵢ
    /// ```
    ///
    /// 于是「谁绕谁」不必回答：两颗恒星都相对同一个点标定。用父帧坐标而不是根帧
    /// 坐标，是因为质心必须落在**本级尺度**上——`1e26` 处算质心会把 `1e16` 的
    /// 间距整个抹掉（[ADR-0049] 同一条算术）。
    ///
    /// 返回 `false`（且不动原点）：帧不存在、`members` 为空、任一坐标/质量非有限、
    /// 总质量非正。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    /// [ADR-0049]: ../../../docs/adr/0049-reference-frame-graph.md
    pub fn set_barycenter(&mut self, id: FrameId, members: &[(Vector, f64)]) -> bool {
        if members.is_empty() {
            return false;
        }
        let mut total_mass = 0.0f64;
        let mut weighted = Vector::ZERO;
        for (pos, mass) in members {
            let (px, py, pz) = (pos.x, pos.y, pos.z);
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                return false;
            }
            if !mass.is_finite() || *mass <= 0.0 {
                return false;
            }
            total_mass += *mass;
            // 逐项乘加，顺序固定 → 同一组输入永远给出同一位置（确定性）。
            weighted += *pos * *mass;
        }
        if !total_mass.is_finite() || total_mass <= 0.0 {
            return false;
        }
        self.set_origin(id, Offset::from_vector(weighted / total_mass))
    }

    /// 两个帧的最近公共祖先（含「一方是另一方的祖先」的情形）。
    ///
    /// 跨尺度换算必须走这里而不是绕根：两个 `1e26` 量级的坐标相减会抵消掉
    /// 全部有效位（`1e26` 的 ulp 是 `2.2e10 m`），而两个 `1e16` 的坐标相减
    /// 只剩 ~2 m 的误差。这也是 [`FrameGraph::separation`] 的实现基础。
    pub fn nearest_common_ancestor(&self, a: FrameId, b: FrameId) -> Option<FrameId> {
        let mut cur = a;
        loop {
            let f = self.frame(cur)?;
            if self.is_ancestor(f.id, b) {
                return Some(f.id);
            }
            cur = f.parent?;
        }
    }

    /// 把 `frame` 里的坐标沿父链升到祖先帧 `ancestor`（`ancestor` 必须是祖先）。
    fn position_in_ancestor(
        &self,
        frame: FrameId,
        local: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        let mut pos = local;
        let mut cur = frame;
        loop {
            if cur == ancestor {
                return Ok(pos);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let parent = f.parent.ok_or(FrameError::DifferentRoot)?;
            // p_parent = origin + rotation * p_frame
            pos = Position::from_vector(f.rotation() * pos.to_vector()) + f.origin;
            cur = parent;
        }
    }

    /// 把祖先帧 `ancestor` 里的坐标降到 `frame`（`ancestor` 必须是祖先）。
    fn position_from_ancestor(
        &self,
        frame: FrameId,
        point: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        if frame == ancestor {
            return Ok(point);
        }
        // 收集 ancestor → frame 的路径（叶在最后）：升到 `ancestor` 就停，
        // 不能一路收到根——那会把「祖先之外的兄弟分支」也套进来。
        let mut path = Vec::with_capacity(MAX_FRAME_DEPTH as usize + 1);
        let mut cur = frame;
        while cur != ancestor {
            let f = *self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f);
            cur = f.parent.ok_or(FrameError::DifferentRoot)?;
        }
        let mut pos = point;
        for f in path.into_iter().rev() {
            // p_frame = rot⁻¹ · (p_parent - origin)
            let local = pos - f.origin();
            pos = Position::from_vector(f.rotation().inverse() * local.to_vector());
        }
        Ok(pos)
    }

    /// 把 `source` 帧里的坐标换到 `target` 帧（两帧必须同根）。
    /// 走**最近公共祖先**而不是绕根：换算路径最短，舍入最少。
    pub fn position_in(
        &self,
        target: FrameId,
        local: Position,
        source: FrameId,
    ) -> Result<Position, FrameError> {
        if source == target {
            return Ok(local);
        }
        let nca = self
            .nearest_common_ancestor(source, target)
            .ok_or(FrameError::DifferentRoot)?;
        let in_nca = self.position_in_ancestor(source, local, nca)?;
        self.position_from_ancestor(target, in_nca, nca)
    }

    /// 把根帧坐标换到 `target` 帧（根 → 叶，逐级「移 + 反转」）。
    pub fn position_from_root(
        &self,
        target: FrameId,
        root: Position,
    ) -> Result<Position, FrameError> {
        let root_id = self.root_of(target)?;
        self.position_from_ancestor(target, root, root_id)
    }

    /// 两个（帧, 坐标）之间的位移，**在最近公共祖先的坐标里**；从 `b` 指向 `a`。
    ///
    /// 这是跨尺度引力唯一的合法输入（力律只接收 [`Offset`]，见
    /// [ADR-0048](../../../docs/adr/0048-relative-quantities-in-force-laws.md)）：
    /// 两帧同根时差值有定义；不同根时返回 [`FrameError::DifferentRoot`]，
    /// 而不是悄悄给出一个「宇宙绝对坐标」。
    ///
    /// 选公共祖先而不是根，是为了避免大坐标相消：本地行星与本地星系核心的
    /// 位移在星系帧里算，误差是 `1e16` 的 ulp（~2 m），在根帧里算是 `1e26`
    /// 的 ulp（~`2.2e10 m`）。
    pub fn separation(
        &self,
        a_frame: FrameId,
        a_local: Position,
        b_frame: FrameId,
        b_local: Position,
    ) -> Result<Offset, FrameError> {
        if a_frame == b_frame {
            return Ok(Offset::between(a_local, b_local));
        }
        let nca = self
            .nearest_common_ancestor(a_frame, b_frame)
            .ok_or(FrameError::DifferentRoot)?;
        let a = self.position_in_ancestor(a_frame, a_local, nca)?;
        let b = self.position_in_ancestor(b_frame, b_local, nca)?;
        Ok(Offset::between(a, b))
    }
}
