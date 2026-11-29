//! 参考系句柄。

/// 参考系句柄。由 [`super::FrameGraph`] 分配，删除后不复用（本模块不提供删除）。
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
    /// 传的是 `index + 1`）。正常 Rust 代码应当传递 `FrameId` 本身——本函数
    /// 不做存在性检查，伪造的下标会得到 `UnknownFrame`（查询时才会暴露）。
    #[inline]
    pub fn from_index(index: u32) -> Self {
        Self(index)
    }
}
