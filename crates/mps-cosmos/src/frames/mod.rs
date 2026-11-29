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
//! # 文件结构
//!
//! 拆成「一个概念一个文件」，而不是一坨 900 行：
//!
//! ```text
//! frames/mod.rs            模块文档 + 再导出（外部路径 mps_cosmos::frames::* 不变）
//! frames/level.rs          FrameLevel 枚举 + MAX_FRAME_DEPTH
//! frames/hierarchy/        标准层级：每级一个文件，各自声明自己（ADR-0054）
//!     mod.rs               LevelInfo 表 + LEVELS + 深度预算
//!     universe.rs  galaxy.rs  sector.rs  barycenter.rs
//!     star.rs  planet.rs  satellite.rs
//! frames/id.rs             FrameId
//! frames/frame.rs          Frame（单帧记录）
//! frames/error.rs          FrameError
//! frames/graph/mod.rs      FrameGraph 本体 + 槽分配
//! frames/graph/create.rs   建图：add_root* / add_child* / add_sector
//! frames/graph/edit.rs     改状态：set_* / advance_rotations / translate_all
//! frames/graph/query.rs    查询：深度 / 祖先 / 根 / 互相作用闸门
//! frames/graph/transform.rs 坐标变换：最近公共祖先（NCA）/ position / separation
//! ```
//!
//! 拆分的边界是**动词**（建 / 改 / 查 / 换）和**层级**（宇宙…卫星），不是行数：
//! 想找「卫星是怎么定义的」就去 `hierarchy/satellite.rs`，想找「跨尺度减法在哪」
//! 就去 `graph/transform.rs`。
//!
//! # 本模块**不**做的事
//!
//! - 不碰 `CosmosWorld`、不走 rapier、不加 C ABI（P1 是纯数学 + 图，零 ABI 成本）；
//! - 不做时间演化：帧偏移在 P1 里是常量。历元/线性漂移留给 P2（解析传播）；
//! - 不判断「两个体是否真的接触」：只提供 [`FrameGraph::can_interact`] 的
//!   **层级**闸门（同系祖先关系才允许），空间近场判据仍由调用方算。
//!
//! [ADR-0049]: ../../../../docs/adr/0049-reference-frame-graph.md

mod error;
mod frame;
mod graph;
mod id;
mod level;

/// 标准层级（宇宙 → 星系 → 星域 → 多星标定点 → 恒星 → 行星 → 卫星，[ADR-0054]）。
///
/// 公开是为了让 **Rust / JNI 侧**能枚举「有几个层级、各叫什么、典型尺度多大」，
/// 而不必在宿主代码里再抄一份常量表。C 宿主看不到这张表（`cbindgen.toml` 挡掉了
/// `LevelInfo` / `LEVELS`——里面是 `&'static str` 与 `f64`，对 C 没有意义），
/// C 侧拿层级走 `cosmos_frame_level()` 的整数序号即可。
///
/// [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md
pub mod hierarchy;

pub use error::FrameError;
pub use frame::Frame;
pub use graph::FrameGraph;
pub use hierarchy::LevelInfo;
pub use id::FrameId;
pub use level::{FrameLevel, MAX_FRAME_DEPTH};
