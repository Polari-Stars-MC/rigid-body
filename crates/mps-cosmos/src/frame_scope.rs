//! 帧作用域：把「体属于哪个参考系」从约定变成显式状态（P2，[ADR-0050]）。
//!
//! [ADR-0049](../../../docs/adr/0049-reference-frame-graph.md) 给了参考系图，
//! 但帧图本身只是数学——没有任何体住在里面。本模块补上那一半：
//!
//! ```text
//! 权威状态：  (frame_id, 本帧坐标)         ← 小量，全尺度上 ~1e-16 相对精度
//! 缓存视图：  rigid_body.translation       ← 根帧坐标，供给 arena / 查询 / 宿主
//! ```
//!
//! # 为什么权威状态必须是帧内坐标
//!
//! `1e26 m` 处的 f64 ulp 是 `2.2e10 m`，60 秒的轨道运动（~450 km）在那个量级上
//! **一个位都不动**（ADR-0049 实测）。所以根帧坐标不能承载多尺度动力学，它只能是
//! 一个给人看/给宿主读的缓存视图。`translation` 保留根帧坐标是有意的：arena、
//! 无线电、洛希/希尔半径、`recenter` 全部按根帧读它，改成帧内坐标会让这些
//! 地方**静默**算错。
//!
//! # 边界（这三条是刻意的）
//!
//! 1. **带帧体只支持无旋转帧。** 旋转帧里的动力学需要科氏力与离心力，本模块
//!    没有实现它们；用旋转帧做动力学等于静默算错。`assign` 会拒绝
//!    （[`FrameError::RotatingFrameNotSupported`]）。旋转帧仍可用于**换算**
//!    （[`FrameGraph::position_in`]），只是不能住体。
//! 2. **带帧体不进 `RapierForce` 路径。** 那条路径把力交给 rapier 的
//!    semi-implicit Euler，积分发生在 `translation`（根帧）里，帧内精度无处安放。
//!    `CosmosWorld::assign_frame` 在该模式下直接拒绝。
//! 3. **跨帧不做接触。** rapier 的求解器按根帧坐标配对，跨帧接触需要在接触时刻
//!    做变换，它做不到。带帧体的 collider 被分到「每帧一组」的碰撞组，与其它帧
//!    互不作用（[`FrameScope::collision_groups_for`]）。当前 cosmos 不创建 collider，
//!    所以这一步今天是空实现——钩子先就位，等 collider API 落地即可生效。
//!
//! [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md

use crate::frames::{FrameError, FrameGraph, FrameId};
use crate::offset::{Offset, Position};
use rapier3d::prelude::{Group, InteractionGroups, InteractionTestMode, RigidBodyHandle, Vector};

/// 一个带帧体的权威状态：本帧坐标 + 速度。
///
/// 速度是平移不变量，所以在**无旋转帧**下它可以直接存根帧速度。这条约束与
/// [`FrameScope`] 文档的第 1 条是同一条（旋转帧被拒绝）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameLocalState {
    /// 所属参考系。
    pub frame: FrameId,
    /// 本帧里的坐标（米）。这是权威值。
    pub position: Position,
    /// 速度（m/s）。无旋转帧下与根帧速度逐位相同。
    pub velocity: Vector,
}

/// 帧作用域：参考系图 + 每体的权威帧内状态。
///
/// 按 arena 槽号索引（与 `perturbations`、`kahan_state` 同一套约定）；删除刚体后
/// 槽号会被 rapier 复用，所以 `CosmosWorld` 在移除刚体时必须 [`Self::forget`]。
#[derive(Clone, Debug, Default)]
pub struct FrameScope {
    graph: FrameGraph,
    /// 按 arena 槽号的权威状态。`None` = 该体不做帧作用域（走根帧老路径）。
    states: Vec<Option<FrameLocalState>>,
    /// 带帧体的句柄列表（热路径遍历用，避免每子步扫全体）。
    framed: Vec<RigidBodyHandle>,
}

impl FrameScope {
    /// 空作用域：没有帧（连根帧都没有），也没有带帧体。
    ///
    /// `is_active() == false` 时 `CosmosWorld` 走与改动前**逐位相同**的路径。
    pub fn new() -> Self {
        Self::default()
    }

    /// 参考系图（只读）。
    pub fn graph(&self) -> &FrameGraph {
        &self.graph
    }

    /// 参考系图（可变）：加帧、改帧原点。改帧原点**不会**移动已存的帧内坐标——
    /// 这是帧内坐标作为权威状态的好处（改坐标系的定义不动物理）。
    pub fn graph_mut(&mut self) -> &mut FrameGraph {
        &mut self.graph
    }

    /// 是否有任何体带帧。
    ///
    /// 热路径的门：`false` 时 `CosmosWorld` 完全不走帧逻辑，行为与改动前逐位一致。
    pub fn is_active(&self) -> bool {
        !self.framed.is_empty()
    }

    /// 带帧体的句柄列表（顺序 = 分配顺序）。
    pub fn framed_handles(&self) -> &[RigidBodyHandle] {
        &self.framed
    }

    /// 某体的权威状态；不带帧返回 `None`。
    pub fn state(&self, handle: RigidBodyHandle) -> Option<FrameLocalState> {
        let idx = handle.into_raw_parts().0 as usize;
        self.states.get(idx).copied().flatten()
    }

    /// 某体是否带帧。
    pub fn is_framed(&self, handle: RigidBodyHandle) -> bool {
        self.state(handle).is_some()
    }

    /// 带帧体数。
    pub fn len(&self) -> usize {
        self.framed.len()
    }

    /// 没有带帧体。
    pub fn is_empty(&self) -> bool {
        self.framed.is_empty()
    }

    /// 把刚体登记到 `frame` 下，用它的**当前根帧坐标**作为起点（体不跳位）。
    ///
    /// 拒绝情形（都是「会静默算错」而不是风格问题）：
    /// - `frame` 不存在 → [`FrameError::UnknownFrame`]；
    /// - 帧带非恒等姿态 → [`FrameError::RotatingFrameNotSupported`]（缺科氏/离心项）；
    /// - 根帧坐标非有限 → [`FrameError::NonFiniteOrigin`]。
    ///
    /// # 什么时候**不能**用这个入口
    ///
    /// 它靠「根帧坐标 − 帧原点」求帧内坐标，而这一步在根帧已经丢掉有效位时会
    /// 得到**错的值**：体在 `1e26 m` 处的行星帧里、离帧原点 `7e6 m`，但
    /// `1e26 + 7e6 == 1e26`（该量级 ulp 是 `2.2e10 m`），相减得 0。
    ///
    /// 换句话说：**从根帧坐标反推帧内坐标，前提是根帧坐标本来就存得下它。**
    /// 存不下时（正是帧作用域存在的理由）用 [`Self::assign_local`] 直接给帧内坐标。
    pub fn assign(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        root_position: Vector,
        velocity: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        if !root_position.x.is_finite()
            || !root_position.y.is_finite()
            || !root_position.z.is_finite()
        {
            return Err(FrameError::NonFiniteOrigin);
        }
        let f = *self.graph.frame(frame).ok_or(FrameError::UnknownFrame)?;
        if f.is_rotating() {
            return Err(FrameError::RotatingFrameNotSupported);
        }
        let root = self.graph.root_of(frame)?;
        let local = self
            .graph
            .position_in(frame, Position::from_vector(root_position), root)?;
        self.assign_local(handle, frame, local, velocity)
    }

    /// 把刚体登记到 `frame` 下，**直接给帧内坐标**（不代表从根帧坐标反推）。
    ///
    /// 这是多尺度场景的正确入口：帧内坐标是小量、总是存得下；根帧坐标只是缓存
    /// 视图，从它反推会丢位（见 [`Self::assign`] 的说明）。
    ///
    /// 拒绝情形与 [`Self::assign`] 相同（帧不存在 / 旋转帧 / 非有限坐标）。
    pub fn assign_local(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
        velocity: Vector,
    ) -> Result<FrameLocalState, FrameError> {
        if !local.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let f = *self.graph.frame(frame).ok_or(FrameError::UnknownFrame)?;
        if f.is_rotating() {
            return Err(FrameError::RotatingFrameNotSupported);
        }
        let state = FrameLocalState {
            frame,
            position: local,
            velocity,
        };
        let idx = handle.into_raw_parts().0 as usize;
        if idx >= self.states.len() {
            self.states.resize(idx + 1, None);
        }
        if self.states[idx].is_none() {
            self.framed.push(handle);
        }
        self.states[idx] = Some(state);
        Ok(state)
    }

    /// 更新带帧体的帧内位置（积分器写回用）。
    pub fn set_local_position(&mut self, handle: RigidBodyHandle, position: Position) {
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(Some(state)) = self.states.get_mut(idx) {
            state.position = position;
        }
    }

    /// 更新带帧体的速度。
    pub fn set_velocity(&mut self, handle: RigidBodyHandle, velocity: Vector) {
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(Some(state)) = self.states.get_mut(idx) {
            state.velocity = velocity;
        }
    }

    /// 取消某体的帧作用域（回到根帧老路径）。返回被取消的状态。
    pub fn detach(&mut self, handle: RigidBodyHandle) -> Option<FrameLocalState> {
        let idx = handle.into_raw_parts().0 as usize;
        let prev = self.states.get_mut(idx)?.take()?;
        self.framed.retain(|h| *h != handle);
        Some(prev)
    }

    /// 遗忘某体（刚体被移除时调用，防槽号复用后旧帧冒充新帧）。
    ///
    /// 与 `packed u64` 句柄的代数问题同源（ADR-0045 的教训）：rapier 的
    /// `Arena::remove` 会留下墓碑并复用槽号，不清就会读到一个属于**旧体**的
    /// 帧内状态。
    pub fn forget(&mut self, handle: RigidBodyHandle) {
        let idx = handle.into_raw_parts().0 as usize;
        if let Some(slot) = self.states.get_mut(idx) {
            *slot = None;
        }
        self.framed.retain(|h| *h != handle);
    }

    /// 帧内坐标 → 根帧坐标（缓存视图）。
    pub fn root_position(
        &self,
        handle: RigidBodyHandle,
        state: FrameLocalState,
    ) -> Result<Position, FrameError> {
        let _ = handle;
        let root = self.graph.root_of(state.frame)?;
        self.graph.position_in(root, state.position, state.frame)
    }

    /// 两个带帧体之间的位移，在它们的**最近公共祖先**里算（从 `b` 指向 `a`）。
    ///
    /// 这是跨帧引力唯一正确的入口：直接拿两根帧坐标相减等于把两套坐标系混用。
    pub fn separation(
        &self,
        a: RigidBodyHandle,
        b: RigidBodyHandle,
    ) -> Option<Result<Offset, FrameError>> {
        let sa = self.state(a)?;
        let sb = self.state(b)?;
        Some(
            self.graph
                .separation(sa.frame, sa.position, sb.frame, sb.position),
        )
    }

    /// 带帧体到「根帧坐标点」的位移，在 `frame` 里算。
    ///
    /// 用于把根帧里的天体/n-body 源换算到带帧体的坐标系里（源本身不带宽坐标
    /// 时，它的根帧坐标就是 `position`）。
    pub fn offset_to_root_point(
        &self,
        handle: RigidBodyHandle,
        root_point: Vector,
    ) -> Option<Result<Offset, FrameError>> {
        let s = self.state(handle)?;
        let root = match self.graph.root_of(s.frame) {
            Ok(r) => r,
            Err(e) => return Some(Err(e)),
        };
        let probe_root = match self.graph.position_in(root, s.position, s.frame) {
            Ok(p) => p,
            Err(e) => return Some(Err(e)),
        };
        Some(Ok(Offset::between(
            probe_root,
            Position::from_vector(root_point),
        )))
    }

    /// 带帧体的碰撞分组：**每帧一组，只与同帧作用**。
    ///
    /// 返回 `None` 表示该体不带帧（调用方应保持原有分组不动）。分组位取
    /// `1 + frame.index() % 31`（bit 1..31），**刻意避开 bit 0**：rapier 的
    /// `Group::GROUP_1`（bit 0）是不带帧体的默认 membership，占了它会让
    /// 「不带帧体 ↔ frame 0 体」意外通过双向测试（不带帧体 filter 是 `ALL`），
    /// 等于给跨帧接触漏一个后门。
    ///
    /// 规则比 [`FrameGraph::can_interact`] **更严**：层级闸门允许祖先/后代帧
    /// 相互作用（远场引力需要），但求解器接触只在同帧成立——跨帧接触需要在
    /// 接触时刻做坐标变换，rapier 的接触求解器做不到。
    pub fn collision_groups_for(&self, handle: RigidBodyHandle) -> Option<InteractionGroups> {
        let s = self.state(handle)?;
        let group = Group::from_bits_truncate(Self::frame_group_bit(s.frame));
        Some(InteractionGroups::new(
            group,
            group,
            InteractionTestMode::And,
        ))
    }

    /// 帧对应的碰撞组位：`1 + index % 31`，避开 bit 0 与「不带帧默认组」冲突。
    fn frame_group_bit(frame: FrameId) -> u32 {
        1u32 << (1 + frame.index() % 31)
    }
}
