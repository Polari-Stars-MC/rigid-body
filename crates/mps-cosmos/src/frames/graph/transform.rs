//! 换坐标：最近公共祖先（NCA）与逐级变换。
//!
//! 这是整个模块**为什么存在**的那部分：跨尺度换算必须走 NCA，不能绕根走。
//! 两个 `1e26` 量级的坐标相减会抵消掉全部有效位（`1e26` 的 ulp 是 `2.2e10 m`），
//! 而两个 `1e16` 的坐标相减只剩 ~2 m 的误差。选公共祖先就是把减法放在**两个
//! 坐标真正共享的那个尺度**上做。
//!
//! # 正向与反向是两条路
//!
//! - 子 → 祖先（`position_in_ancestor`）：逐级「转 + 移」；
//! - 祖先 → 子（`position_from_ancestor`）：逐级「移 + 反转」。
//!
//! 恒等旋转 + 2 的幂偏移时两者互逆且**逐位精确**（加法可逆），守门测试正是用
//! 这个性质证明「链式变换本身不引入误差」。

use super::FrameGraph;
use crate::frames::{FrameError, FrameId};
use crate::offset::{Offset, Position};
use rapier3d::prelude::Rotation;

impl FrameGraph {
    /// 本帧姿态相对根帧的旋转（逐级相乘）。
    pub fn rotation_in_root(&self, id: FrameId) -> Result<Rotation, FrameError> {
        // 先收集从帧到根的路径，再从根往叶乘，保持与 `position_in_root` 同序。
        let mut path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize + 1);
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f.rotation());
            match f.parent {
                None => break,
                Some(parent) => cur = parent,
            }
        }
        let mut rot = Rotation::IDENTITY;
        for r in path.into_iter().rev() {
            rot *= r;
        }
        Ok(rot)
    }

    /// 把子帧里的坐标换到根帧。
    ///
    /// **只给展示/缓存用**：这条路径沿链累加，深度越深误差越大
    /// （`1e26` 处 6 级之后可达 `1e11 m`）。力评估必须走
    /// [`Self::separation`] 的 NCA 口径。
    pub fn position_in_root(&self, id: FrameId, local: Position) -> Result<Position, FrameError> {
        if !local.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let mut pos = local;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let rotated = Position::from_vector(f.rotation() * pos.to_vector());
            match f.parent {
                None => return Ok(rotated),
                Some(parent) => {
                    pos = rotated + f.origin;
                    cur = parent;
                }
            }
        }
    }

    /// 本帧原点在**根帧**坐标里的位置（即 `position_in_root(id, ORIGIN)`）。
    ///
    /// 无旋转链上它就是各级 `origin` 之和。带帧体的积分用它把根帧里的天体/n-body
    /// 源搬进本帧坐标：`p_frame = p_root - origin_in_root`（无旋转时不必转）。
    ///
    /// 见 [`crate::frame_scope`]：只有无旋转帧能承载动力学，所以这里对承载方
    /// 永远是纯平移，误差就是一次减法。
    pub fn origin_in_root(&self, id: FrameId) -> Result<Position, FrameError> {
        self.position_in_root(id, Position::ORIGIN)
    }

    /// 两个帧的最近公共祖先（含「一方是另一方的祖先」的情形）。
    ///
    /// 跨尺度换算必须走这里而不是绕根：两个 `1e26` 量级的坐标相减会抵消掉
    /// 全部有效位（`1e26` 的 ulp 是 `2.2e10 m`），而两个 `1e16` 的坐标相减
    /// 只剩 ~2 m 的误差。这也是 [`FrameGraph::separation`] 的实现基础。
    pub fn nearest_common_ancestor(&self, a: FrameId, b: FrameId) -> Option<FrameId> {
        let mut cur = a;
        loop {
            let f = self.frame(cur)?;
            if self.is_ancestor(f.id, b) {
                return Some(f.id);
            }
            cur = f.parent?;
        }
    }

    /// 把 `frame` 里的坐标沿父链升到祖先帧 `ancestor`（`ancestor` 必须是祖先）。
    fn position_in_ancestor(
        &self,
        frame: FrameId,
        local: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        let mut pos = local;
        let mut cur = frame;
        loop {
            if cur == ancestor {
                return Ok(pos);
            }
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            let parent = f.parent.ok_or(FrameError::DifferentRoot)?;
            // p_parent = origin + rotation * p_frame
            pos = Position::from_vector(f.rotation() * pos.to_vector()) + f.origin;
            cur = parent;
        }
    }

    /// 把祖先帧 `ancestor` 里的坐标降到 `frame`（`ancestor` 必须是祖先）。
    fn position_from_ancestor(
        &self,
        frame: FrameId,
        point: Position,
        ancestor: FrameId,
    ) -> Result<Position, FrameError> {
        if frame == ancestor {
            return Ok(point);
        }
        // 收集 ancestor → frame 的路径（叶在最后）：升到 `ancestor` 就停，
        // 不能一路收到根——那会把「祖先之外的兄弟分支」也套进来。
        // 存**引用**而不是复制：`Frame` 含 `BigInt`，不是 `Copy`。
        let mut path = Vec::with_capacity(crate::frames::MAX_FRAME_DEPTH as usize + 1);
        let mut cur = frame;
        while cur != ancestor {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f);
            cur = f.parent().ok_or(FrameError::DifferentRoot)?;
        }
        let mut pos = point;
        for f in path.into_iter().rev() {
            // p_frame = rot⁻¹ · (p_parent - origin)
            let local = pos - f.origin();
            pos = Position::from_vector(f.rotation().inverse() * local.to_vector());
        }
        Ok(pos)
    }

    /// 把 `source` 帧里的坐标换到 `target` 帧（两帧必须同根）。
    /// 走**最近公共祖先**而不是绕根：换算路径最短，舍入最少。
    pub fn position_in(
        &self,
        target: FrameId,
        local: Position,
        source: FrameId,
    ) -> Result<Position, FrameError> {
        if source == target {
            return Ok(local);
        }
        let nca = self
            .nearest_common_ancestor(source, target)
            .ok_or(FrameError::DifferentRoot)?;
        let in_nca = self.position_in_ancestor(source, local, nca)?;
        self.position_from_ancestor(target, in_nca, nca)
    }

    /// 把根帧坐标换到 `target` 帧（根 → 叶，逐级「移 + 反转」）。
    pub fn position_from_root(
        &self,
        target: FrameId,
        root: Position,
    ) -> Result<Position, FrameError> {
        let root_id = self.root_of(target)?;
        self.position_from_ancestor(target, root, root_id)
    }

    /// 两个（帧, 坐标）之间的位移，**在最近公共祖先的坐标里**；从 `b` 指向 `a`。
    ///
    /// 这是跨尺度引力唯一的合法输入（力律只接收 [`Offset`]，见 [ADR-0048]）：
    /// 两帧同根时差值有定义；不同根时返回 [`FrameError::DifferentRoot`]，
    /// 而不是悄悄给出一个「宇宙绝对坐标」。
    ///
    /// 选公共祖先而不是根，是为了避免大坐标相消：本地行星与本地星系核心的
    /// 位移在星系帧里算，误差是 `1e16` 的 ulp（~2 m），在根帧里算是 `1e26`
    /// 的 ulp（~`2.2e10 m`）。
    ///
    /// [ADR-0048]: ../../../../../docs/adr/0048-relative-quantities-in-force-laws.md
    pub fn separation(
        &self,
        a_frame: FrameId,
        a_local: Position,
        b_frame: FrameId,
        b_local: Position,
    ) -> Result<Offset, FrameError> {
        if a_frame == b_frame {
            return Ok(Offset::between(a_local, b_local));
        }
        let nca = self
            .nearest_common_ancestor(a_frame, b_frame)
            .ok_or(FrameError::DifferentRoot)?;
        let a = self.position_in_ancestor(a_frame, a_local, nca)?;
        let b = self.position_in_ancestor(b_frame, b_local, nca)?;
        Ok(Offset::between(a, b))
    }
}
