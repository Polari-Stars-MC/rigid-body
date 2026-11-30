//! 建图：加根、加子帧、加星域区块。
//!
//! 所有入口最终都落到 [`FrameGraph::push_child`](super::FrameGraph) 这一个分配点
//! （根帧除外，它的父是 `None`）。

use super::FrameGraph;
use crate::frames::{Frame, FrameError, FrameId, FrameLevel};
use crate::offset::Offset;
use crate::sector::{SectorIndex, SectorLattice};
use rapier3d::prelude::{Rotation, Vector};

impl FrameGraph {
    /// 新建一个根帧（原点在根坐标里就是 `ZERO`，姿态恒等）。
    ///
    /// 多根是合法的：两个互不相关的星系各自一棵树。跨树求坐标会得到
    /// [`FrameError::DifferentRoot`]——这正是「它们之间没有共同参考系」的表达。
    pub fn add_root(&mut self) -> FrameId {
        let id = FrameId::from_index(self.frames.len() as u32);
        self.frames.push(Some(Frame {
            id,
            parent: None,
            origin: Offset::ZERO,
            rotation: None,
            angular_velocity: Vector::ZERO,
            level: None,
            sector: None,
            domain: None,
            name: None,
        }));
        id
    }

    /// 新建一个**带层级**的根帧（标准链的顶层，通常是宇宙或星系）。
    ///
    /// 见 [ADR-0054](../../../../../docs/adr/0054-cosmos-frame-hierarchy.md)。
    pub fn add_root_leveled(&mut self, level: FrameLevel) -> FrameId {
        let id = self.add_root();
        if let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        {
            slot.level = Some(level);
        }
        id
    }

    /// 在 `parent` 下新建一帧，原点相对父帧偏移 `origin`（可选姿态 `rotation`）。
    ///
    /// 深度限制：`depth(parent) + 1 > MAX_FRAME_DEPTH` 时返回
    /// [`FrameError::DepthExceeded`]；`origin` 非有限时返回
    /// [`FrameError::NonFiniteOrigin`]。
    ///
    /// 角速度为零：静态帧。要转动帧用 [`Self::add_child_spinning`]。
    /// **不声明层级**——这条是给老调用方的通用入口；标准链用
    /// [`Self::add_child_leveled`]。
    pub fn add_child(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, Vector::ZERO, None, None, None)
    }

    /// 在 `parent` 下新建一个**转动**帧：姿态 `rotation`、角速度
    /// `angular_velocity`（父帧度量，rad/s）。
    ///
    /// 行星固连系就是这一种：`rotation` 是当前历元的姿态，
    /// `angular_velocity = (0, 0, rotation_rate)`，`step` 每步推进姿态。
    /// 住进这种帧的体会拿到科氏力与离心力（[ADR-0051]）。
    ///
    /// [ADR-0051]: ../../../../../docs/adr/0051-rotating-frame-dynamics.md
    pub fn add_child_spinning(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
    ) -> Result<FrameId, FrameError> {
        self.push_child(parent, origin, rotation, angular_velocity, None, None, None)
    }

    /// 按**标准层级**在 `parent` 下建帧，并校验层级单调（[ADR-0054]）。
    ///
    /// 父帧已声明层级且 `parent.level.can_parent(child)` 为假时返回
    /// [`FrameError::LevelOutOfOrder`]。父帧未声明层级时无法校验，按允许处理
    /// （老图没有层级信息，拒它反而破坏兼容）。
    ///
    /// `origin` / `rotation` / `angular_velocity` 语义与 [`Self::add_child_spinning`]
    /// 相同。
    ///
    /// # 这条**不**建星域区块
    ///
    /// 传 `FrameLevel::Sector` 只会得到一个**层级标记**（`Frame::sector()` 是
    /// `None`）。真正的格点区块走 [`Self::add_sector`]——它的原点由格点算，不接受
    /// 自由偏移。见 [`super::super::hierarchy::sector`]。
    ///
    /// [ADR-0054]: ../../../../../docs/adr/0054-cosmos-frame-hierarchy.md
    pub fn add_child_leveled(
        &mut self,
        parent: FrameId,
        origin: Offset,
        rotation: Option<Rotation>,
        angular_velocity: Vector,
        level: FrameLevel,
    ) -> Result<FrameId, FrameError> {
        let parent_level = self.frame(parent).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && !pl.can_parent(level)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: level,
            });
        }
        self.push_child(
            parent,
            origin,
            rotation,
            angular_velocity,
            Some(level),
            None,
            None,
        )
    }

    /// 在星系帧 `galaxy` 下建一个**星域**帧，原点由 i128 格点算出（[ADR-0055]）。
    ///
    /// 这是星域区块的唯一合法建法：原点**不能**由调用方随便给。星域是均匀格点，
    /// `origin = index × 2^edge_exp` 精确可表示、相邻星域间距恒等于边长——这两条
    /// 精确性正是「用整数而不是浮点偏移」的全部理由。允许自由偏移就等于把它们
    /// 丢掉。
    ///
    /// 拒绝：`galaxy` 不存在或层级不允许（星域必须在 `FrameLevel::Sector` 之上）、
    /// 索引超出 `2^52`（原点不再精确）、索引/原点的换算失败。
    ///
    /// [ADR-0055]: ../../../../../docs/adr/0055-sector-lattice.md
    pub fn add_sector(
        &mut self,
        galaxy: FrameId,
        lattice: SectorLattice,
        index: SectorIndex,
    ) -> Result<FrameId, FrameError> {
        let origin = lattice
            .origin_of(index)
            .ok_or(FrameError::SectorIndexOutOfRange)?;
        let parent_level = self.frame(galaxy).ok_or(FrameError::UnknownParent)?.level();
        if let Some(pl) = parent_level
            && !pl.can_parent(FrameLevel::Sector)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: FrameLevel::Sector,
            });
        }
        self.push_child(
            galaxy,
            origin,
            None,
            Vector::ZERO,
            Some(FrameLevel::Sector),
            Some((index, lattice.edge_exp())),
            None,
        )
    }

    /// 在宇宙帧 `universe` 下建一个**宇宙域**帧，原点由 BigInt 格点算出（[ADR-0056]）。
    ///
    /// 与 [`Self::add_sector`] 同构，只是索引是任意精度、原点**不是**逐位精确的
    /// （域是粗锚点，见 [`crate::domain`] 模块文档）。
    ///
    /// 拒绝：`universe` 不存在或层级不允许（域必须在 `FrameLevel::Domain` 之上）、
    /// 索引超 256 位（[`FrameError::DomainIndexOutOfRange`]）、原点换算溢出。
    ///
    /// [ADR-0056]: ../../../../../docs/adr/0056-universe-domain-lattice.md
    pub fn add_domain(
        &mut self,
        universe: FrameId,
        lattice: crate::domain::DomainLattice,
        index: crate::domain::DomainIndex,
    ) -> Result<FrameId, FrameError> {
        let origin = lattice
            .origin_of(&index)
            .ok_or(FrameError::DomainIndexOutOfRange)?;
        // 编码在这里做一次并缓存进帧：arena 每体每步只拷这 96 字节，不再分配。
        let entry = crate::domain::DomainEntry::new(index, lattice.edge_exp())
            .ok_or(FrameError::DomainIndexOutOfRange)?;
        let parent_level = self
            .frame(universe)
            .ok_or(FrameError::UnknownParent)?
            .level();
        if let Some(pl) = parent_level
            && !pl.can_parent(FrameLevel::Domain)
        {
            return Err(FrameError::LevelOutOfOrder {
                parent: pl,
                child: FrameLevel::Domain,
            });
        }
        self.push_child(
            universe,
            origin,
            None,
            Vector::ZERO,
            Some(FrameLevel::Domain),
            None,
            Some(entry),
        )
    }
}
