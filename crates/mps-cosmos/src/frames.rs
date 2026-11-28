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
//! # 本模块**不**做的事
//!
//! - 不碰 `CosmosWorld`、不走 rapier、不加 C ABI（P1 是纯数学 + 图，零 ABI 成本）；
//! - 不做时间演化：帧偏移在 P1 里是常量。历元/线性漂移留给 P2（解析传播）；
//! - 不判断「两个体是否真的接触」：只提供 [`FrameGraph::can_interact`] 的
//!   **层级**闸门（同系祖先关系才允许），空间近场判据仍由调用方算。
//!
//! [ADR-0049]: ../../../docs/adr/0049-reference-frame-graph.md

use crate::offset::{Offset, Position};
use rapier3d::prelude::Rotation;

/// 从根到叶的最大跳数（根帧深度 = 0）。
///
/// 每跳引入约 1 ulp 的相对舍入，深度越大误差越大；3 跳（4 层）已经够表达
/// 「宇宙 → 星系 → 恒星系 → 行星」这一条常用链，再深就该用解析传播而不是
/// 继续叠坐标系。
pub const MAX_FRAME_DEPTH: u32 = 3;

/// 参考系句柄。由 [`FrameGraph`] 分配，删除后不复用（本模块不提供删除）。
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
    /// 传的是 `index + 1`）。正常 Rust 代码应当传递 [`FrameId`] 本身——本函数
    /// 不做存在性检查，伪造的下标会得到 `UnknownFrame`（查询时才会暴露）。
    #[inline]
    pub fn from_index(index: u32) -> Self {
        Self(index)
    }
}

/// 参考系：一个原点 + 一个可选姿态，都相对父帧。
///
/// 它只描述**坐标怎么换**，不描述物理。「世界坐标」只是根帧坐标的一个特例。
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    id: FrameId,
    parent: Option<FrameId>,
    origin: Offset,
    rotation: Option<Rotation>,
}

impl Frame {
    /// 本帧句柄。
    #[inline]
    pub fn id(&self) -> FrameId {
        self.id
    }

    /// 父帧；根帧为 `None`。
    #[inline]
    pub fn parent(&self) -> Option<FrameId> {
        self.parent
    }

    /// 本帧原点在父帧坐标里的位移。
    #[inline]
    pub fn origin(&self) -> Offset {
        self.origin
    }

    /// 本帧姿态相对父帧的旋转；`None` 等价于恒等。
    #[inline]
    pub fn rotation(&self) -> Rotation {
        self.rotation.unwrap_or(Rotation::IDENTITY)
    }

    /// 是否带非恒等姿态（旋转帧，例如行星固连系）。
    #[inline]
    pub fn is_rotating(&self) -> bool {
        self.rotation.is_some()
    }
}

/// 参考系图的操作错误。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// `add_child` 的父帧不存在。
    UnknownParent,
    /// 查询的帧不存在（句柄伪造/已被丢弃）。
    UnknownFrame,
    /// 链深度超过 [`MAX_FRAME_DEPTH`]。
    DepthExceeded,
    /// 两个帧不在同一棵树上，没有合法的公共坐标。
    DifferentRoot,
    /// 帧偏移含 `NaN`/`Inf`。
    NonFiniteOrigin,
    /// 该帧带非恒等姿态，不能用于承载动力学（缺科氏/离心项）。
    ///
    /// 见 [`crate::frame_scope`] 文档第 1 条：旋转帧可以用于坐标换算，但把体
    /// 住进去会让积分器少算两个惯性力，等于静默算错。
    RotatingFrameNotSupported,
    /// 当前积分模式不支持帧作用域。
    ///
    /// `RapierForce` 路径把力交给 rapier 的 semi-implicit Euler，积分发生在
    /// `translation`（根帧）里，帧内精度无处安放。见 [`crate::frame_scope`]
    /// 文档第 2 条。
    UnsupportedIntegrationMode,
}

/// 一棵参考系树（森林：允许多个根）。
///
/// 句柄按下标分配，`Vec` 保证 `O(1)` 取帧；不提供删除，所以句柄不会失效
/// ——这是刻意的：句柄复用会让缓存/录制里的旧帧冒充新帧
/// （[ADR-0045](../../../docs/adr/0045-lazy-shared-exact-values.md) 的同一条教训）。
#[derive(Clone, Debug, Default)]
pub struct FrameGraph {
    frames: Vec<Option<Frame>>,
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

    /// 新建一个根帧（原点在根坐标里就是 `ZERO`，姿态恒等）。
    ///
    /// 多根是合法的：两个互不相关的星系各自一棵树。跨树求坐标会得到
    /// [`FrameError::DifferentRoot`]——这正是「它们之间没有共同参考系」的表达。
    pub fn add_root(&mut self) -> FrameId {
        let id = FrameId(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: None,
            origin: Offset::ZERO,
            rotation: None,
        }));
        id
    }

    /// 在 `parent` 下新建一帧，原点相对父帧偏移 `origin`（可选姿态 `rotation`）。
    ///
    /// 深度限制：`depth(parent) + 1 > MAX_FRAME_DEPTH` 时返回
    /// [`FrameError::DepthExceeded`]；`origin` 非有限时返回
    /// [`FrameError::NonFiniteOrigin`]。
    pub fn add_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
    ) -> Result<FrameId, FrameError> {
        if !origin.is_finite() {
            return Err(FrameError::NonFiniteOrigin);
        }
        let depth = self.depth(parent)?;
        if depth + 1 > MAX_FRAME_DEPTH {
            return Err(FrameError::DepthExceeded);
        }
        let id = FrameId(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: Some(parent),
            origin,
            rotation,
        }));
        Ok(id)
    }

    /// 取帧描述。
    pub fn frame(&self, id: FrameId) -> Option<&Frame> {
        self.frames.get(id.0 as usize).and_then(|f| f.as_ref())
    }

    /// 帧的深度（根 = 0）。
    pub fn depth(&self, id: FrameId) -> Result<u32, FrameError> {
        let mut depth = 0u32;
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(depth),
                Some(parent) => {
                    depth += 1;
                    if depth > MAX_FRAME_DEPTH {
                        // 图本身不可能构造出这种形状（add_child 会拒），
                        // 出现即说明内部不一致，按深度错误上报而不是死循环。
                        return Err(FrameError::DepthExceeded);
                    }
                    cur = parent;
                }
            }
        }
    }

    /// 所属根帧。
    pub fn root_of(&self, id: FrameId) -> Result<FrameId, FrameError> {
        let mut cur = id;
        loop {
            let f = self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            match f.parent {
                None => return Ok(f.id),
                Some(parent) => cur = parent,
            }
        }
    }

    /// `a` 是否为 `b` 的祖先（含相等）。
    pub fn is_ancestor(&self, a: FrameId, b: FrameId) -> bool {
        let mut cur = b;
        loop {
            let Some(f) = self.frame(cur) else {
                return false;
            };
            if f.id == a {
                return true;
            }
            match f.parent {
                None => return false,
                Some(parent) => cur = parent,
            }
        }
    }

    /// 层级闸门：两个帧是否允许直接计算相互作用。
    ///
    /// 规则是**祖先关系**（或同帧）：一条链上相邻的尺度共享同一片空间，可以做
    /// 近场/远场计算；兄弟树（两个不同星系、两颗不同恒星）之间没有天然公共
    /// 参考系，必须先显式建立桥接帧，否则不做。
    ///
    /// 这只是**层级**闸门，不回答「距离多远」——空间判据（近场阈值、软化半径）
    /// 仍由调用方按各自物理决定。
    pub fn can_interact(&self, a: FrameId, b: FrameId) -> bool {
        self.is_ancestor(a, b) || self.is_ancestor(b, a)
    }

    /// 本帧姿态相对根帧的旋转（逐级相乘）。
    pub fn rotation_in_root(&self, id: FrameId) -> Result<Rotation, FrameError> {
        // 先收集从帧到根的路径，再从根往叶乘，保持与 `position_in_root` 同序。
        let mut path = Vec::with_capacity(MAX_FRAME_DEPTH as usize + 1);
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

    /// 把每个帧的原点整体平移 `offset`（父帧坐标里）。
    ///
    /// `CosmosWorld::recenter` 用它保持「浮动原点平移」与帧作用域自洽：帧内
    /// 坐标是权威值、不随世界平移变动，所以平移必须落在**帧原点**上。
    /// 帧内坐标保持不变正是本设计的要点——一次减法挪坐标系，不动动力学状态。
    pub fn translate_all(&mut self, offset: Offset) {
        for slot in self.frames.iter_mut().flatten() {
            slot.origin += offset;
        }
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
        let mut path = Vec::with_capacity(MAX_FRAME_DEPTH as usize + 1);
        let mut cur = frame;
        while cur != ancestor {
            let f = *self.frame(cur).ok_or(FrameError::UnknownFrame)?;
            path.push(f);
            cur = f.parent.ok_or(FrameError::DifferentRoot)?;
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
    ///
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
    /// 这是跨尺度引力唯一的合法输入（力律只接收 [`Offset`]，见
    /// [ADR-0048](../../../docs/adr/0048-relative-quantities-in-force-laws.md)）：
    /// 两帧同根时差值有定义；不同根时返回 [`FrameError::DifferentRoot`]，
    /// 而不是悄悄给出一个「宇宙绝对坐标」。
    ///
    /// 选公共祖先而不是根，是为了避免大坐标相消：本地行星与本地星系核心的
    /// 位移在星系帧里算，误差是 `1e16` 的 ulp（~2 m），在根帧里算是 `1e26`
    /// 的 ulp（~`2.2e10 m`）。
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
