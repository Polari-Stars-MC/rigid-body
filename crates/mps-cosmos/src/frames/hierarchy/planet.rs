//! 行星 —— 层级 `6`。
//!
//! # 是什么
//!
//! 一颗行星。挂在恒星（或标定点）下，卫星帧挂在它下面。
//!
//! # 为什么行星是「固连系」的典型宿主
//!
//! 行星自转意味着地表坐标系相对恒星系转动。本 crate 用**转动帧**表达它：行星帧
//! 的 `rotation` 是当前历元姿态、`angular_velocity = (0, 0, rate)`，每步按
//! `ω·dt` 推进姿态（[ADR-0051]）。住进这种帧的体会自动拿到科氏力与离心力。
//!
//! 只允许**单级**转动：行星绕自身轴转、恒星系不转是合法的；两层都转需要逐跳
//! 坐标变换，本 crate 没有实现，
//! [`check_single_level_rotation`](super::super::FrameGraph::check_single_level_rotation)
//! 显式拒绝（非共轴时近似会静默算错）。
//!
//! # 尺度
//!
//! `1e6`–`1e9 m`（行星半径到行星间距）。
//!
//! [ADR-0051]: ../../../../../docs/adr/0051-rotating-frame-dynamics.md

use super::LevelInfo;

/// 本级的表项。
pub const INFO: LevelInfo = LevelInfo {
    rank: 6,
    name: "planet",
    scale_m: 1.0e7,
    lattice_backed: false,
};
