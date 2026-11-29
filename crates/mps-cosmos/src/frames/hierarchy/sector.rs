//! 星域 —— 层级 `3`，星系内部的**均匀区块**（[ADR-0055]）。
//!
//! # 是什么
//!
//! 星系内部按均匀格点切成的一块空间。它是整条链里**唯一**必须由整数格点承载
//! 的层级（[`LevelInfo::lattice_backed`] 为 `true`），因为「一个点属于哪个星域」
//! 必须是**离散、无抖动**的判定：浮点除法在边界附近会让天体在相邻两星域间来回
//! 跳，跳一次就换一次坐标系，轨迹于是莫名拐一下。
//!
//! 精确性由三条性质保证（都在 [`crate::sector`] 里）：
//!
//! 1. 归属 `floor(x / edge)`：`edge = 2^k`，除法只动指数 → 无舍入 → 唯一整数；
//! 2. 原点 `index × 2^k`：`|index| ≤ 2^52` 时整数→浮点精确；
//! 3. 相邻换算：相邻原点之差**恒等于** `edge`，一次加减就够。
//!
//! # 两种「星域帧」，别混
//!
//! | 建法 | 层级 | 带格点索引？ | 用途 |
//! | --- | --- | --- | --- |
//! | [`FrameGraph::add_sector`](super::super::FrameGraph::add_sector) | `Sector` | **是** | 真正的区块，原点由格点算 |
//! | [`FrameGraph::add_child_leveled`](super::super::FrameGraph::add_child_leveled)`(.., Sector)` | `Sector` | 否 | 只标层级，用于纯层级测试（如 NCA 精度链） |
//!
//! 后者不建区块是**刻意保留**的：它让「只关心层级序」的图（合成 5 级链测最近
//! 公共祖先）不必为了过校验去编造格点参数。代价是这种帧的
//! [`Frame::sector`](super::super::Frame::sector) 是 `None`，`sector_of` 会跳过它。
//! 要区块就用 `add_sector`，那条路上原点**不接受**调用方自由给。
//!
//! # 尺度
//!
//! 默认边长 `2^53 m ≈ 0.95 ly`，见 [`crate::sector::DEFAULT_SECTOR_EDGE_EXP`]。
//! 星域内部的局部坐标落在 `[0, edge)`，所以相对精度是 `1e-16 × edge`，而不是
//! `1e-16 × 星系尺度`——这就是「均匀分域保住精度」的量化含义。
//!
//! [ADR-0055]: ../../../../../docs/adr/0055-sector-lattice.md

use super::LevelInfo;

/// 本级的表项。
pub const INFO: LevelInfo = LevelInfo {
    rank: 3,
    name: "sector",
    scale_m: 9.007_199_254_740_992e15, // 2^53 m，即默认边长
    lattice_backed: true,
};
