//! 恒星 —— 层级 `5`。
//!
//! # 是什么
//!
//! 一颗恒星（含单星系统的中心天体）。它的坐标通常是相对
//! [标定点](super::barycenter) 或星域给的，行星帧挂在它下面。
//!
//! 恒星帧是**引力中心的载体**：`CosmosWorld` 的天体源（`CelestialSource`）可以
//! 声明自己属于哪个帧，于是「行星绕恒星」这条力在恒星帧的尺度上算，而不是在
//! 星系帧（`1e21 m`）里算——两地相差 5 个数量级，误差同理。
//!
//! # 尺度
//!
//! `1e9`–`1e12 m`（恒星半径到恒星间距）。在这个尺度上 ulp 约 `1e-7`–`1e-4 m`，
//! 行星轨道（`1e11 m`、`1e-3 m/s` 量级的速度变化）完全够用。

use super::LevelInfo;

/// 本级的表项。
pub const INFO: LevelInfo = LevelInfo {
    rank: 5,
    name: "star",
    scale_m: 1.0e11,
    lattice_backed: false,
};
