//! 宇宙域的**加载 / 卸载 / 状态缓存**（[ADR-0056] §5）。
//!
//! 域是宇宙里的一块，而宇宙理论无限：宿主不可能、也不需要同时把每个域都塞进
//! 内存和 arena。所以域有生命周期：
//!
//! ```text
//!   register ──► loaded ──unload──► unloaded（状态进缓存，体被冻结）
//!                  ▲                    │
//!                  └────── load ────────┘
//! ```
//!
//! # 「缓存」缓存的是什么
//!
//! 缓存的是**权威状态**（[ADR-0050]）：域的每帧的 `origin / rotation /
//! angular_velocity`，以及域内每个带帧体的**帧内坐标与速度**。恢复时必须写回
//! 这些，而不是写回根帧坐标——根帧坐标只是缓存视图，深度一深就丢位。
//!
//! # 卸载为什么必须**冻结**
//!
//! 如果只把状态拷进缓存而不冻结，体在卸载期间继续积分，缓存立刻过期；下次
//! `load` 会把它**拉回旧时刻**——一个静默的「时间倒流」，比不缓存危险得多。
//!
//! 所以卸载把域内的动态体改成 `Fixed`，加载时恢复原来的体型。这样「卸载」等于
//! 「冻结 + 存档」，语义闭合。
//!
//! # 这个模块**不**做的事
//!
//! 不释放内存（帧与体的槽位保留，只是内容被冻结/缓存）。真正的释放要靠宿主丢弃
//! 整个世界；域粒度只保证「不活跃的域不占 arena 带宽」，不保证「不占进程内存」。
//!
//! [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
//! [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md

use crate::domain::DomainIndex;
use crate::frames::FrameId;
use crate::offset::{Offset, Position};
use rapier3d::prelude::{RigidBodyHandle, RigidBodyType, Rotation, Vector};

/// 一个域被卸载时存下来的**权威状态**。
///
/// `PartialEq` 是给存档层用的：读回来的归档要与内存里的缓存逐字段相等，才谈得上
/// 「存进去再读出来是同一个状态」。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DomainCache {
    /// 域内每帧：`(帧, 原点, 姿态, 角速度)`。
    pub frames: Vec<(FrameId, Offset, Rotation, Vector)>,
    /// 域内每个带帧体：`(句柄, 帧内坐标, 速度, 卸载前的体型)`。
    ///
    /// 体型要存：卸载时改成 `Fixed` 冻结，加载时必须恢复**原来**的体型，否则一个
    /// 本来就静止的物体会在重载后从 `Fixed` 变 `Dynamic`（凭空开始下落）。
    /// 元组是 (句柄, 帧内坐标, 线速度, 角速度, 体型)。
    ///
    /// **角速度必须在**：卸载时 set_body_type(Fixed) 会让 Rapier 把
    /// els 整体清零（线速度与角速度一起）。只存线速度的话，一次
    /// unload→load 之后自转永久归零——而自转角速度是轨道之外最容易被忽略、
    /// 又最容易被力矩放大的量。线速度也别指望后面有人重建：不带帧的体没有任何
    /// 路径会重新算它。
    pub bodies: Vec<(RigidBodyHandle, Position, Vector, Vector, RigidBodyType)>,
}

/// 一个已登记的域。
#[derive(Clone, Debug)]
pub struct DomainSlot {
    /// 该域的帧（帧图里 `FrameLevel::Domain` 的那一帧）。
    pub frame: FrameId,
    /// 格点索引。
    pub index: DomainIndex,
    /// 边长指数。
    pub edge_exp: u32,
    /// `None` = 已加载（状态在仿真里）；`Some` = 已卸载（状态在这个缓存里）。
    pub cache: Option<DomainCache>,
}

impl DomainSlot {
    /// 是否已加载。
    #[inline]
    pub fn is_loaded(&self) -> bool {
        self.cache.is_none()
    }
}

/// 域注册表：登记哪些域存在、各自是否加载、卸载时状态在哪。
///
/// 句柄按下标分配、不删除——与 [`crate::frames::FrameGraph`] 同一条理由：删了再建
/// 会让缓存里的旧记录冒充新域。
#[derive(Clone, Debug, Default)]
pub struct DomainRegistry {
    slots: Vec<DomainSlot>,
}

impl DomainRegistry {
    /// 空表。
    pub fn new() -> Self {
        Self { slots: Vec::new() }
    }

    /// 登记一个域。同一个帧重复登记返回 `false`（幂等，不覆盖已有缓存）。
    pub fn register(&mut self, frame: FrameId, index: DomainIndex, edge_exp: u32) -> bool {
        if self.slot(frame).is_some() {
            return false;
        }
        self.slots.push(DomainSlot {
            frame,
            index,
            edge_exp,
            cache: None,
        });
        true
    }

    /// 已登记的域数。
    pub fn len(&self) -> usize {
        self.slots.len()
    }

    /// 是否一个域都没登记。
    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    /// 按帧查。
    pub fn slot(&self, frame: FrameId) -> Option<&DomainSlot> {
        self.slots.iter().find(|s| s.frame == frame)
    }

    /// 按帧定位（可写）。
    pub fn slot_mut(&mut self, frame: FrameId) -> Option<&mut DomainSlot> {
        self.slots.iter_mut().find(|s| s.frame == frame)
    }

    /// 该域是否已加载；`None` = 没登记过这个帧。
    pub fn is_loaded(&self, frame: FrameId) -> Option<bool> {
        self.slot(frame).map(|s| s.is_loaded())
    }

    /// 已加载的域数（宿主用它决定「活跃域预算」）。
    pub fn loaded_count(&self) -> usize {
        self.slots.iter().filter(|s| s.is_loaded()).count()
    }

    /// 已卸载的域数。
    pub fn unloaded_count(&self) -> usize {
        self.slots.iter().filter(|s| !s.is_loaded()).count()
    }

    /// 已登记的域帧列表（按登记顺序）。
    ///
    /// 世界快照要用它：注册表状态本身是**世界状态**的一部分——冷启动后若不重建，
    /// 卸载态的域内体会永久停在 Fixed（快照存的是冻结后的体型），而且没有任何
    /// 错误。见 ADR-0058 §7。
    pub fn frames(&self) -> impl Iterator<Item = FrameId> + '_ {
        self.slots.iter().map(|s| s.frame)
    }

    /// 该域帧是否是**已卸载**的域（供 arena 热路径判断「这体要不要上传」）。
    ///
    /// `None`（没登记）按「加载」处理：不登记的帧不该因为注册表缺项就从宿主眼里
    /// 消失——那是隐形的数据丢失。
    #[inline]
    pub fn is_unloaded(&self, frame: FrameId) -> bool {
        matches!(self.slot(frame), Some(s) if !s.is_loaded())
    }
}
