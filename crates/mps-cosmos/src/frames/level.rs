//! 层级枚举与深度预算（[ADR-0054]）。
//!
//! 这里的枚举是**数字**（`0..=7`，C ABI 的 `COSMOS_LEVEL_*` 逐值对应），
//! 每一级「是什么、多大量级、有什么约束」写在 [`super::hierarchy`] 的同名文件里。
//! 两处分开是因为职责不同：本文件决定**编号**（ABI 依赖它，不能动），
//! `hierarchy/` 描述**含义**（会随认识变化）。
//!
//! [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md

use super::hierarchy;

/// 标准层级：沿这条链下降，一次一级尺度。
///
/// ```text
/// 宇宙 → 宇宙域 → 星系 → 星域 → 多星标定点 → 恒星 → 行星 → 卫星
/// ```
///
/// # 为什么要有这个枚举
///
/// 深度上限只是一个数，它挡不住「把一个卫星帧直接挂在宇宙根下」——那种图在
/// 数值上是合法的（坐标照样能换算），但它**丢掉了几何意义**：跨尺度换算会绕开
/// 应有的公共祖先，于是又回到「两个 `1e26` 相减」的老问题。层级让这种错误在
/// [`super::FrameGraph::add_child_leveled`] 时就被拒掉，而不是等某条轨迹悄悄偏了
/// 才被发现。
///
/// 校验只有一条规则：**子帧的层级必须严格深于父帧**。允许跳级（行星直接挂在
/// 恒星下），不允许反序（卫星是行星的父帧）。
///
/// 多恒星用 [`FrameLevel::Barycenter`] 做标定点：两颗以上恒星的公共质心作为一个
/// 参考点，各恒星帧挂在它下面。这样「恒星 A 与恒星 B 谁在绕谁」不必回答——
/// 两者都相对同一个点标定。
///
/// 每级的具体含义见 [`hierarchy`] 下各自的文件。
///
/// [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md
/// [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
pub enum FrameLevel {
    /// 宇宙（惯性参考的顶层）。
    Universe = 0,
    /// **宇宙域**：宇宙里的一块，用 BigInt 格点索引标识（[ADR-0056]）。
    Domain = 1,
    /// 星系。
    Galaxy = 2,
    /// 星域（星系内的一块）。
    Sector = 3,
    /// **多恒星标定点**：若干恒星的公共质心，恒星帧挂在它下面。
    Barycenter = 4,
    /// 恒星（含单星系统）。
    Star = 5,
    /// 行星。
    Planet = 6,
    /// 卫星。
    Satellite = 7,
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
            1 => Self::Domain,
            2 => Self::Galaxy,
            3 => Self::Sector,
            4 => Self::Barycenter,
            5 => Self::Star,
            6 => Self::Planet,
            7 => Self::Satellite,
            _ => return None,
        })
    }

    /// `self` 能否做 `child` 的父帧：子层级必须严格更深。
    #[inline]
    pub fn can_parent(self, child: Self) -> bool {
        child.rank() > self.rank()
    }

    /// 该级的**表项**（名字、典型尺度、是否必须是格点区块）。
    ///
    /// 与枚举一一对应；`hierarchy::LEVELS` 里有编译期断言钉住这一点。
    #[inline]
    pub fn info(self) -> &'static hierarchy::LevelInfo {
        // 下标必在 `0..LEVELS.len()` 内：枚举只有 7 个变体，表也正好 7 项，
        // 且 `hierarchy` 的 const 断言要求逐项 rank == 下标。
        &hierarchy::LEVELS[self.rank() as usize]
    }

    /// 该级的定宽名字（`"universe"`、`"galaxy"`…）。诊断/日志/录制用。
    ///
    /// 固定成 ASCII 而不是本地化字符串：它会进日志与录制回放的对账信息，
    /// 需要跨端可比对。
    #[inline]
    pub fn name(self) -> &'static str {
        self.info().name
    }
}

/// 参考系链的**深度预算**（[ADR-0054]）。
///
/// 直接由层级表的长度算出（`LEVELS.len() - 1`），不再手写 `6`——手写的数字迟早
/// 会和下表脱节，而「深度够不够放下标准链」正是这张表存在的理由。
///
/// 不设冗余：更深的链该用解析传播，而不是继续叠坐标系。
///
/// # 深度本身不再吃精度，但**根帧视图**会
///
/// 深度不会直接腐蚀动力学：力评估走**最近公共祖先**（[`super::FrameGraph::separation`]
/// 同一口径），每一级只在自己那一级的尺度上做加减。真正随深度变差的是
/// [`super::FrameGraph::origin_in_root`] / [`super::FrameGraph::position_in_root`]
/// 这条**缓存视图**：它沿链累加，每次加法都在当前量级上舍入，6 级之后根帧误差
/// 可达几倍 ulp（`1e26` 处约 `1e11 m`）。
///
/// 所以规则是硬的：**根帧视图只给宿主看，绝不进力评估**。哪一天有人拿
/// `translation` 去算引力，深度就是错的；这也是 [ADR-0050] 把帧内坐标定为权威值
/// 的原因。
///
/// [ADR-0050]: ../../../../docs/adr/0050-frame-scoped-bodies.md
pub const MAX_FRAME_DEPTH: u32 = (hierarchy::LEVELS.len() - 1) as u32;

/// 深度预算是 ABI 可见的数（`add_child` 的拒绝阈值），改动即破坏兼容。
///
/// v3（[ADR-0056]）插入了「宇宙域」一级，预算从 `6` 升到 `7`——这是**破坏性**
/// 改动，所以同时升了 `mps-ffm::ABI_VERSION`。
///
/// [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md
const _: () = assert!(MAX_FRAME_DEPTH == 7);
