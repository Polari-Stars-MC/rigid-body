//! 单帧记录：一个原点 + 一个可选姿态，都相对父帧。

use super::{FrameId, FrameLevel};
use crate::domain::DomainEntry;
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

/// 参考系：一个原点 + 一个可选姿态，都相对父帧。
///
/// 它只描述**坐标怎么换**，不描述物理。「世界坐标」只是根帧坐标的一个特例。
///
/// # 旋转帧（[ADR-0051]）
///
/// `rotation` 非 `None` 时本帧相对父帧带姿态，且**随时间转动**：角速度向量
/// `angular_velocity` 以父帧度量、方向沿转轴。带帧体的动力学因此多两项惯性力
/// （见 [`crate::frame_scope::FrameLocalState`] 与
/// [`crate::frame_scope::FrameScope::inertial_acceleration`]）。
///
/// 姿态本身用 `rotation` 存**当前**值，`step` 时按 `angular_velocity · dt`
/// 前进（[`super::FrameGraph::advance_rotations`]）。这样帧姿态与刚体位姿走同一条
/// 时间线，重演只要复现同样的 `dt` 序列就能逐位对齐。
///
/// # 字段可见性
///
/// 字段是 `pub(crate)` 而不是模块私有：本文件拆出来之后，[`super::FrameGraph`]
/// 的建图/改状态代码住在兄弟模块里（`graph/create.rs`、`graph/edit.rs`），需要直接
/// 读写这两个字段。对外部 crate 仍然是完全封装的——**只有本 crate 能写**，而本
/// crate 里只有帧图会写（没有别的构造点）。
///
/// [ADR-0051]: ../../../../docs/adr/0051-rotating-frame-dynamics.md
#[derive(Clone, Debug)]
pub struct Frame {
    pub(crate) id: FrameId,
    pub(crate) parent: Option<FrameId>,
    pub(crate) origin: Offset,
    pub(crate) rotation: Option<Rotation>,
    pub(crate) angular_velocity: Vector,
    pub(crate) level: Option<FrameLevel>,
    /// 星域帧的**整数格点索引 + 边长指数**（[ADR-0055]）；非星域帧为 `None`。
    ///
    /// 存了两件事而不是只存索引：`edge_exp` 让帧**自描述**——回放/校验时不必
    /// 去问外部「这个星域用的是多大的格」，也不会因为换了格参数而静默错位。
    ///
    /// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
    pub(crate) sector: Option<(SectorIndex, u32)>,
    /// 宇宙域帧的**任意精度格点索引 + 边长指数**（[ADR-0056]）；非域帧为 `None`。
    ///
    /// 与 `sector` 分开一个字段而不是合并成「一个格点」：两者的**数值类型**不同
    /// （`BigInt` vs `i128`）、**编码宽度**不同（96 vs 48 字节）、**精确性**也不同
    /// （域是粗锚点，星域逐位精确）。硬塞进一个 `enum` 只会让每处使用都多一次
    /// 分派，且看不出「域比星域粗」这件事。
    ///
    /// [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md
    pub(crate) domain: Option<DomainEntry>,
    /// 可读名字（`"银河系"` / `"太阳系"` / `"0 号星域"`…）；`None` = 未命名。
    ///
    /// 名字**不参与任何计算**，只服务诊断、录制与文件存档——宿主靠它把一串帧号认成
    /// 现实里的天体。用 `Option<String>` 而不是必填：程序化搭出来的合成链（测试、
    /// 生成器）不该被迫编一个名字，而「没有名字」与「名字是空串」在这里是同义的。
    pub(crate) name: Option<String>,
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

    /// 是否带**显式**姿态（旋转帧，例如行星固连系）。
    ///
    /// 注意：带姿态但 `angular_velocity` 为零是「转到某个角度后停住」——那是
    /// 静态旋转帧，动力学上等价于无旋转（只是坐标轴不一样）。
    #[inline]
    pub fn is_rotating(&self) -> bool {
        self.rotation.is_some()
    }

    /// 本帧相对父帧的角速度（父帧度量，rad/s）。
    ///
    /// 只有它为**非零**时才有科氏/离心项；`rotation` 只是当前角度。
    #[inline]
    pub fn angular_velocity(&self) -> Vector {
        self.angular_velocity
    }

    /// 是否是**转动**帧（角速度非零）——这才是需要惯性力的情形。
    #[inline]
    pub fn is_spinning(&self) -> bool {
        self.angular_velocity != Vector::ZERO
    }

    /// 本帧的标准层级；`None` = 未标注（用 `add_child` 建的老帧）。
    ///
    /// 用 `Option` 而不是默认值：`add_child` 的调用方（测试、手工搭图）本来就没
    /// 声明层级，硬塞一个默认值会让「有没有声明过」这件事消失——而层级校验的
    /// 价值正在于**声明**。
    #[inline]
    pub fn level(&self) -> Option<FrameLevel> {
        self.level
    }

    /// 星域帧的**整数格点索引 + 边长指数**（[ADR-0055]）；非星域帧为 `None`。
    ///
    /// 星域是均匀 i128 格点：索引精确、原点精确、相邻换算精确。查到索引就是查到
    /// 了「这个点在哪个星域」的唯一答案——**没有边界抖动**，这正是用整数而不是
    /// 浮点偏移的理由。
    ///
    /// [ADR-0055]: ../../../../docs/adr/0055-sector-lattice.md
    #[inline]
    pub fn sector(&self) -> Option<(SectorIndex, u32)> {
        self.sector
    }

    /// 宇宙域帧的**任意精度格点索引 + 边长指数**（[ADR-0056]）；非域帧为 `None`。
    ///
    /// 宇宙理论无限，所以域索引用 [`crate::domain::DomainIndex`]（`BigInt`）而不是
    /// 定宽整数。**这一级是粗锚点**：`origin` 由 `index × 2^k` 算出，索引超过
    /// `2^53` 之后 f64 丢位——精度靠下面的层级提供，不靠域本身。
    ///
    /// [ADR-0056]: ../../../../docs/adr/0056-universe-domain-lattice.md
    #[inline]
    pub fn domain(&self) -> Option<(&crate::domain::DomainIndex, u32)> {
        self.domain.as_ref().map(|d| (d.index(), d.edge_exp()))
    }

    /// 域记录本身（含**预编码**的 96 字节）。arena 热路径要它，避免每体每步
    /// 重新对 `BigInt` 编码（见 [`crate::domain::DomainEntry`]）。
    #[inline]
    pub fn domain_entry(&self) -> Option<&crate::domain::DomainEntry> {
        self.domain.as_ref()
    }

    /// 可读名字；`None` = 未命名。
    ///
    /// 只用于诊断/录制/存档，**不参与任何坐标或力的计算**——名字改了不会让任何
    /// 数值结果变化（有测试钉住这一点：改名前后 step 出的状态逐位相同）。
    #[inline]
    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }
}
