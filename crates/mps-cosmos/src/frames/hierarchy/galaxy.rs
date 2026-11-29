//! 星系 —— 层级 `2`。
//!
//! # 是什么
//!
//! 一个引力束缚的恒星系统集合。在标准链里它是「第一个有真实尺度的层级」：
//! 宇宙帧只提供惯性基准，星系帧才第一次说「这片空间在哪儿」。
//!
//! 星系**不是**格点区块——它下面才用星域（`3`）把空间切成均匀块。原因见
//! [`sector`](super::sector)：格点的精确性要求索引不越 `2^52`，而星系内部的
//! 星域数量级（`1e5`）远在界内，星系本身却不需要被切成块。
//!
//! # 尺度
//!
//! `1e21 m` 量级（约 `1e5 ly`）。在星系帧里做加减，ulp 约 `1e5 m`——对恒星
//! （`1e16 m` 间距）够用，对行星（`1e11 m`）就不够了，所以还要继续往下分层。
//!
//! # 建法
//!
//! `add_root_leveled(Galaxy)` 或 `add_child_leveled(universe, ..., Galaxy)`。
//! 星域只能挂在星系（或更深）之下，见
//! [`FrameGraph::add_sector`](super::super::FrameGraph::add_sector)。

use super::LevelInfo;

/// 本级的表项。
pub const INFO: LevelInfo = LevelInfo {
    rank: 2,
    name: "galaxy",
    scale_m: 1.0e21,
    lattice_backed: false,
};
