//! 宇宙 —— 层级 `0`，整条链的根。
//!
//! # 是什么
//!
//! 惯性参考的最顶层。宇宙帧里没有「谁在绕谁」，只有绝对化的位置与姿态；
//! 一切别的层级都是它下面的一棵树。世界可以有**多个**宇宙根（两个互不相关的
//! 星系各一棵树），跨根求坐标返回
//! [`FrameError::DifferentRoot`](super::super::FrameError::DifferentRoot)——
//! 这正是「它们之间没有共同参考系」的表达。
//!
//! # 尺度
//!
//! 没有尺度：`f64::INFINITY`。到了这一级，坐标的数量级已经超出 f64 能分辨的
//! 范围（`1e26 m` 处 ulp ≈ `2.2e10 m`），所以宇宙帧的坐标**只能当展示/缓存
//! 视图**，绝不能拿去算力（[ADR-0050]）。真正的力评估走最近公共祖先。
//!
//! [ADR-0050]: ../../../../../docs/adr/0050-frame-scoped-bodies.md

use super::LevelInfo;

/// 本级的表项。
pub const INFO: LevelInfo = LevelInfo {
    rank: 0,
    name: "universe",
    scale_m: f64::INFINITY,
    lattice_backed: false,
};
