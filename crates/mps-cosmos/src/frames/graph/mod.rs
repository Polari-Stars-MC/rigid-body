//! 参考系图本体与槽分配。
//!
//! 实现按**动词**拆到兄弟文件：`create`（建图）、`edit`（改状态）、`query`
//! （查拓扑）、`transform`（换坐标）。四个文件都写 `impl FrameGraph`——Rust 允许
//! 同一个类型的 `impl` 分散在同一 crate 的任意模块里，所以拆分不会改变任何调用点。

mod create;
mod edit;
mod query;
mod transform;

use super::{Frame, FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

/// 一棵参考系树（森林：允许多个根）。
///
/// 句柄按下标分配，`Vec` 保证 `O(1)` 取帧；不提供删除，所以句柄不会失效
/// ——这是刻意的：句柄复用会让缓存/录制里的旧帧冒充新帧
/// （[ADR-0045](../../../../../docs/adr/0045-lazy-shared-exact-values.md) 的同一条
/// 教训）。
#[derive(Clone, Debug, Default)]
pub struct FrameGraph {
    pub(super) frames: Vec<Option<Frame>>,
}

impl FrameGraph {
    /// 空图（没有根，也没有坐标可言）。
    pub fn new() -> Self {
        Self { frames: Vec::new() }
    }

    /// 已分配的帧数（含已丢弃的槽，当前不提供丢弃所以等于有效帧数）。
    pub fn len(&self) -> usize {
        self.frames.iter().filter(|f| f.is_some()).count()
    }

    /// 是否还没有任何帧。
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// 取帧描述。
    pub fn frame(&self, id: FrameId) -> Option<&Frame> {
        self.frames
            .get(id.index() as usize)
            .and_then(|f| f.as_ref())
    }

    /// 追加一个槽并返回新句柄。**唯一的分配点**。
    ///
    /// 建图（`create.rs`）走的是「先校验、再调本函数」：把「写一个槽」这件事压到
    /// 一处，是保证「句柄 == 下标」这条不变量只有一个地方能破。
    fn push_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: Option<FrameLevel>,
        sector: Option<(SectorIndex, u32)>,
        domain: Option<crate::domain::DomainEntry>,
    ) -> Result<FrameId, super::FrameError> {
        // 非有限校验放在这里而不是各调用点：`add_child_spinning` 和
        // `add_child_leveled` 都要它，各写一遍迟早漏一处。
        if !origin.is_finite()
            || !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return Err(super::FrameError::NonFiniteOrigin);
        }
        let depth = self.depth(parent)?;
        if depth + 1 > super::MAX_FRAME_DEPTH {
            return Err(super::FrameError::DepthExceeded);
        }
        let id = FrameId::from_index(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: Some(parent),
            origin,
            rotation,
            angular_velocity,
            level,
            sector,
            domain,
            name: None,
        }));
        Ok(id)
    }
}
