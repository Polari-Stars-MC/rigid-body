//! 帧图操作错误。
//!
//! 每个变体对应一个 C ABI 状态码（`COSMOS_FRAME_*`，见 `ffi::frame_error_code`）。
//! **变体只增不改**：删改会让旧宿主的分支判断静默走错路。

use super::FrameLevel;

/// 参考系图的操作错误。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// `add_child` 的父帧不存在。
    UnknownParent,
    /// 查询的帧不存在（句柄伪造/已被丢弃）。
    UnknownFrame,
    /// 链深度超过 [`super::MAX_FRAME_DEPTH`]。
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
    /// [ADR-0051]: ../../../../docs/adr/0051-rotating-frame-dynamics.md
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
    /// 所以显式拒绝。见 [`super::FrameGraph::check_single_level_rotation`] 与
    /// [ADR-0051](../../../../docs/adr/0051-rotating-frame-dynamics.md)。
    NestedRotationNotSupported,
    /// 层级反序：子帧的 [`FrameLevel`] 没有严格深于父帧（[ADR-0054]）。
    ///
    /// 这种图数值上能换算，但会绕开应有的公共祖先，把跨尺度换算推回
    /// 「两个 `1e26` 相减」——所以拒在建图时，而不是等某条轨迹悄悄偏了才发现。
    ///
    /// [ADR-0054]: ../../../../docs/adr/0054-cosmos-frame-hierarchy.md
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
    /// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
    SectorIndexOutOfRange,
    /// 宇宙域索引超出 256 位编码范围（[ADR-0056]）。
    ///
    /// `BigInt` 类型本身无界，但 arena 槽 / JNI `byte[]` / C 缓冲都是**定长**
    /// 96 字节。超宽时**拒绝**而不是截断：截断会把「第 `2^300` 号域」静默变成
    /// 「第 `0` 号域」，两个相距 `1e100 m` 的空间叠在一起，而数值上看不出异常。
    ///
    /// [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md
    DomainIndexOutOfRange,
}
