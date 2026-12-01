//! 查拓扑：深度、根、祖先关系、互相作用闸门、单级转动检查。
//!
//! 这一组全部是**只读**的，且都沿父链走。父链长度有硬上限
//! （[`MAX_FRAME_DEPTH`](crate::frames::MAX_FRAME_DEPTH)），所以每个循环都必然
//! 终止——但 `depth` 仍然显式检查上限并报 `DepthExceeded`：图理论上构造不出超深
//! 链（建图时就拒），真出现了说明内部不一致，报错比死循环好。

use super::FrameGraph;
use crate::frames::{FrameError, FrameId};
use crate::offset::Position;
use crate::sector::SectorIndex;
use rapier3d::prelude::Vector;

impl FrameGraph {
    /// 遍历所有有效帧句柄（按下标升序）。FrameGraph 不暴露内部 Vec，所以
    /// 「这个域下面有哪些帧」只能靠它 + [Self::is_ancestor]。
    pub fn ids(&self) -> impl Iterator<Item = FrameId> + '_ {
        self.frames
            .iter()
            .enumerate()
            .filter_map(|(i, f)| f.as_ref().map(|_| FrameId::from_index(i as u32)))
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
                    if depth > crate::frames::MAX_FRAME_DEPTH {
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

    /// 检查本帧能否承载**转动帧动力学**：自身可以转，但祖先不得转动。
    ///
    /// # 为什么祖先不能转
    ///
    /// 一级转动帧的伪力是标准形式：
    ///
    /// ```text
    /// a_rot = a_inertial − 2ω×v − ω×(ω×r)
    /// ```
    ///
    /// 两级嵌套转动时，`a_inertial` 本身要先从惯性系变换到中间帧，`ω` 变成
    /// 「各级角速度按姿态逐跳合成」的向量，`r` 也要变换——公式仍是同一组，
    /// 但三项全都换了坐标系，而本 crate 目前没有逐跳变换的实现。
    ///
    /// 所以**显式拒绝**而不是近似：近似会在非共轴时静默算错（共轴时恰好对，
    /// 那才是最难发现的 bug）。行星固连系（行星绕自身轴转、恒星系不转）是
    /// 单级，正是本阶段要覆盖的情形。
    ///
    /// 见 [ADR-0051](../../../../../docs/adr/0051-rotating-frame-dynamics.md)。
    pub fn check_single_level_rotation(&self, id: FrameId) -> Result<Vector, FrameError> {
        // 借用而不是复制：`Frame` 现在含 `BigInt`（域索引），不再是 `Copy`。
        let f = self.frame(id).ok_or(FrameError::UnknownFrame)?;
        let mut cur = f;
        while let Some(parent_id) = cur.parent() {
            let parent = self.frame(parent_id).ok_or(FrameError::UnknownFrame)?;
            if parent.is_spinning() {
                return Err(FrameError::NestedRotationNotSupported);
            }
            cur = parent;
        }
        Ok(cur.angular_velocity())
    }

    /// 一个**星系坐标**点属于哪个星域——按该图里已有的星域帧的格点参数查。
    ///
    /// 用法与语义：星域划分必须全局一致（同一星系只会用一种边长），所以这里取
    /// **任一**星域帧的 `edge_exp`；图里还没有星域帧时返回 `None`（没有划分，
    /// 无从谈归属）。用 `SectorLattice::index_of` 做精确除法，**不是**近似。
    ///
    /// 注意 `add_child_leveled(.., Sector)` 建的帧不带格点参数，会被跳过——那种帧
    /// 只是层级标记，不是区块。见 [`crate::frames::hierarchy::sector`]。
    pub fn sector_of(&self, galaxy_local: Position) -> Option<SectorIndex> {
        let edge_exp = self
            .frames
            .iter()
            .flatten()
            .find_map(|f| f.sector.map(|(_, e)| e))?;
        crate::sector::SectorLattice::new(edge_exp)?.index_of(galaxy_local)
    }

    /// 一个**世界坐标**点属于哪个宇宙域——按该图里已有的域帧的格点参数查。
    ///
    /// 与 [`Self::sector_of`] 同构：图里还没有域帧时返回 `None`（没有划分，无从
    /// 谈归属）。域索引是 `BigInt`，所以任意远的世界坐标都查得出唯一答案。
    ///
    /// 注意结果是**粗**的：域边长远大于任何内部结构，而且 `f64 → BigInt` 只保留
    /// f64 已有的有效位。这一级的职责是「归到哪一块」，不是精确分割。
    pub fn domain_of(&self, world: Position) -> Option<crate::domain::DomainIndex> {
        let edge_exp = self
            .frames
            .iter()
            .flatten()
            .find_map(|f| f.domain.as_ref().map(|d| d.edge_exp()))?;
        crate::domain::DomainLattice::new(edge_exp)?.index_of(world)
    }
    /// 按**名字**查帧（第一个匹配；名字不必唯一）。
    ///
    /// 名字是宿主与数据层之间的天然键：预置星表用恒星名、系外行星用行星名。有了
    /// 这个入口，C ABI 就不必要求宿主保存帧号，也不必给 `build_*` 入口加输出数组。
    ///
    /// 复杂度是 `O(n)` 线性扫描——帧数量是场景级的（几十到几百），不值得为它维护
    /// 一张反向索引并在 `set_name` 时保持同步（那会引入「索引与真值不一致」这一整类
    /// bug）。真的需要频繁按名字查时再优化。
    pub fn frame_by_name(&self, name: &str) -> Option<FrameId> {
        self.frames
            .iter()
            .flatten()
            .find(|f| f.name() == Some(name))
            .map(|f| f.id())
    }

    /// 所有名字等于 `name` 的帧（同名帧在手工场景里是可能的）。
    pub fn frames_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = FrameId> + 'a {
        self.frames
            .iter()
            .flatten()
            .filter(move |f| f.name() == Some(name))
            .map(|f| f.id())
    }
}
