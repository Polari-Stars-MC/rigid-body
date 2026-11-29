//! 标准层级的**形式化表**（[ADR-0054]）：宇宙 → 宇宙域 → 星系 → 星域 →
//! 多星标定点 → 恒星 → 行星 → 卫星。
//!
//! 每一级一个文件，各自声明「我叫什么、典型的空间尺度是多少、是否必须是格点
//! 区块」。这样问「卫星是什么」只需要打开 `satellite.rs`，不必在一片 900 行的
//! 文件里翻。
//!
//! # 这张表和 `FrameLevel` 的分工
//!
//! - [`super::FrameLevel`] 决定**编号**（`0..=7`，C ABI 的 `COSMOS_LEVEL_*` 依赖
//!   它，不能动）；
//! - 本模块决定**含义**（名字、尺度、约束），会随认识变化。
//!
//! 两者的一致性由下面几条 `const` 断言钉住：表长 == 8，且第 i 项的 `rank` == i。
//! 换句话说「枚举加了一级但忘了加文件」在**编译期**就红。
//!
//! # 为什么要「典型尺度」
//!
//! 它不参与任何计算，只服务两件事：给人一个量级锚点（`1e7 m` 的行星 vs
//! `1e24 m` 的宇宙域）；给诊断/录制一个「这个坐标该落在哪一级」的合理性检查。
//! 写成数据而不是注释，是因为注释不会进日志。
//!
//! [ADR-0054]: ../../../../../docs/adr/0054-cosmos-frame-hierarchy.md

pub mod barycenter;
pub mod domain;
pub mod galaxy;
pub mod planet;
pub mod satellite;
pub mod sector;
pub mod star;
pub mod universe;

/// 一级的元数据。字段都是编译期常量，`LEVELS` 因而是零成本的静态表。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LevelInfo {
    /// 层级序号（与 [`super::FrameLevel`] 的判别值相同）。
    pub rank: u8,
    /// 定宽 ASCII 名字（诊断/日志/录制对账用，跨端可比对）。
    pub name: &'static str,
    /// 典型空间尺度（米）。**不参与计算**，只做量级锚点与合理性检查。
    /// 最顶层用 `f64::INFINITY`（宇宙没有「尺度」）。
    pub scale_m: f64,
    /// 该级是否**必须**由整数格点区块承载（宇宙域与星域是）。
    ///
    /// `true` 意味着合法实例应当来自带格点参数的建法
    /// （`FrameGraph::add_domain` / `FrameGraph::add_sector`），而不是
    /// `add_child_leveled`。见 `domain.rs` / `sector.rs` 的说明。
    pub lattice_backed: bool,
}

/// 全部层级，按 `rank` 升序。
///
/// 顺序即深度（越靠后越细），[`super::MAX_FRAME_DEPTH`] 由本表长度算出。
pub const LEVELS: [LevelInfo; 8] = [
    universe::INFO,
    domain::INFO,
    galaxy::INFO,
    sector::INFO,
    barycenter::INFO,
    star::INFO,
    planet::INFO,
    satellite::INFO,
];

/// 按序号查表项（越界返回 `None`）。
pub fn info(rank: u8) -> Option<&'static LevelInfo> {
    LEVELS.get(rank as usize)
}

/// 表长必须等于枚举变体数，且逐项 `rank` 必须等于下标。
///
/// 这条让「加了一级却忘了加文件 / 顺序排错」变成编译错误，而不是运行期的
/// `LEVELS[rank]` 越界 panic。
const _: () = {
    assert!(LEVELS.len() == 8);
    assert!(LEVELS[0].rank == 0);
    assert!(LEVELS[1].rank == 1);
    assert!(LEVELS[2].rank == 2);
    assert!(LEVELS[3].rank == 3);
    assert!(LEVELS[4].rank == 4);
    assert!(LEVELS[5].rank == 5);
    assert!(LEVELS[6].rank == 6);
    assert!(LEVELS[7].rank == 7);
    // 宇宙域与星域是仅有的两个「必须由格点承载」的层级。
    assert!(LEVELS[1].lattice_backed);
    assert!(LEVELS[3].lattice_backed);
};
