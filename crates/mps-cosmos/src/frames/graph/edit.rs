//! 改状态：位移、姿态、角速度、星域元数据、整体平移、质心标定点。
//!
//! 这些入口的共同点是**不改拓扑**——父子关系与层级在建图时就定了，这里只改
//! 数值状态。回放（[ADR-0053]）与 `recenter` 全靠这一组。

use super::FrameGraph;
use crate::frames::FrameId;
use crate::offset::Offset;
use crate::sector::SectorIndex;
use rapier3d::prelude::{Rotation, Vector};

impl FrameGraph {
    /// 设置某帧的角速度（`0` = 停止转动）。
    ///
    /// 非有限角速度返回 `false` 且**不动**原值：一个 `NaN` 角速度会让整条链的姿态
    /// 在下一步变成 `NaN`，而 `NaN` 姿态的帧在排查时看起来「只是没转」。
    pub fn set_angular_velocity(&mut self, id: FrameId, angular_velocity: Vector) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        if !angular_velocity.x.is_finite()
            || !angular_velocity.y.is_finite()
            || !angular_velocity.z.is_finite()
        {
            return false;
        }
        slot.angular_velocity = angular_velocity;
        true
    }

    /// 设置某帧的星域区块元数据（回放用，[ADR-0055]）。
    ///
    /// 回放必须能还原它：区块索引是**权威元数据**（`Frame::sector()`），不是从原点
    /// 反推出来的派生量。虽然 `origin = index × 2^k` 可逆，但「这帧是不是区块」
    /// 这个判断在反推时没有依据——所以录制把它记下来，这里写回去。
    ///
    /// 返回 `false`：帧不存在、`edge_exp > crate::sector::MAX_EDGE_EXP`、或索引超出精确半径
    /// （`SectorIndexOutOfRange` 的同一判据，不在这里放宽）。
    ///
    /// [ADR-0055]: ../../../../../docs/adr/0055-sector-lattice.md
    pub fn set_sector(&mut self, id: FrameId, index: SectorIndex, edge_exp: u32) -> bool {
        if edge_exp > crate::sector::MAX_EDGE_EXP || !index.is_representable() {
            return false;
        }
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.sector = Some((index, edge_exp));
        true
    }

    /// 设置某帧的宇宙域格点元数据（回放用，[ADR-0056]）。
    ///
    /// 返回 `false`：帧不存在、`edge_exp > crate::sector::MAX_EDGE_EXP`、或索引超 256 位编码范围。
    ///
    /// [ADR-0056]: ../../../../../docs/adr/0056-universe-domain-lattice.md
    /// 清除一个帧的**宇宙域**元数据（帧保留，只是不再是域）。
    ///
    /// 回放需要它：v5 录制里「这一帧不是域」是一个**确定的事实**，不是「没有信息」。
    /// 只写不清的话，目标世界原有的域归属会留下来——回放结果取决于目标是空世界
    /// 还是已经跑过的世界，同一份录制给出两种身份。
    pub fn clear_domain(&mut self, id: FrameId) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.domain = None;
        true
    }

    /// 清除一个帧的**星域**元数据。理由同 [Self::clear_domain]。
    pub fn clear_sector(&mut self, id: FrameId) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.sector = None;
        true
    }

    pub fn set_domain(
        &mut self,
        id: FrameId,
        index: crate::domain::DomainIndex,
        edge_exp: u32,
    ) -> bool {
        // `DomainEntry::new` 同时做宽度检查与编码，所以这里不必再单独判一次。
        let Some(entry) = crate::domain::DomainEntry::new(index, edge_exp) else {
            return false;
        };
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.domain = Some(entry);
        true
    }

    /// 设置某帧的**可读名字**（`None` = 清空）。
    ///
    /// 名字只服务诊断/录制/存档，不进任何计算。返回 `false` = 帧不存在。
    ///
    /// 空串按 `None` 处理：存档里「没有名字」只有一个表示，否则「空名字」与
    /// 「无名字」会在往返后互相冒充。
    pub fn set_name(&mut self, id: FrameId, name: Option<&str>) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.name = name.filter(|s| !s.is_empty()).map(str::to_owned);
        true
    }

    /// 设置某帧相对父帧的姿态。
    ///
    /// 恒等姿态存成 `None`（而不是 `Some(IDENTITY)`）：`is_rotating()` 才能继续
    /// 表示「这帧有没有非平凡姿态」，旋转合成也少一次无意义的四元数乘法。
    pub fn set_rotation(&mut self, id: FrameId, rotation: Rotation) -> bool {
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.rotation = if rotation == Rotation::IDENTITY {
            None
        } else {
            Some(rotation)
        };
        true
    }

    /// 设置某帧相对父帧的原点。
    ///
    /// 回放（[ADR-0053]）需要它：恢复必须是「把状态设成录制值」，不能只在帧缺失时
    /// 新建——已存在的帧停在旧姿态上，续跑就会从错误角度出发。
    ///
    /// [ADR-0053]: ../../../../../docs/adr/0053-frame-replay-driver.md
    pub fn set_origin(&mut self, id: FrameId, origin: Offset) -> bool {
        if !origin.is_finite() {
            return false;
        }
        let Some(slot) = self
            .frames
            .get_mut(id.index() as usize)
            .and_then(|f| f.as_mut())
        else {
            return false;
        };
        slot.origin = origin;
        true
    }

    /// 按各自角速度把**所有帧的姿态**前进 `dt`（一次 `step` 一次）。
    ///
    /// 只在 `angular_velocity` 非零的帧上做，且**逐帧独立**：姿态是相对父帧的，
    /// 父帧转动不会自动带动子帧的 `rotation`（子帧若要与父帧共转，给子帧同样的
    /// 角速度——这让「行星固连系随行星转」与「卫星惯性系不随行星转」两种配置
    /// 都能表达）。
    ///
    /// 确定性：`Rotation::from_scaled_axis(ω·dt) * r` 是纯函数，同样的 `dt` 序列
    /// 给出逐位相同的姿态序列——重演只要复现 `dt` 就能对齐（[ADR-0051]）。
    ///
    /// [ADR-0051]: ../../../../../docs/adr/0051-rotating-frame-dynamics.md
    pub fn advance_rotations(&mut self, dt: f64) {
        if !dt.is_finite() || dt == 0.0 {
            return;
        }
        for slot in self.frames.iter_mut().flatten() {
            if slot.angular_velocity == Vector::ZERO {
                continue;
            }
            let delta = Rotation::from_scaled_axis(slot.angular_velocity * dt);
            slot.rotation = Some(delta * slot.rotation());
        }
    }

    /// 把世界原点平移 `offset`：只动**根帧**的原点。
    ///
    /// `CosmosWorld::recenter` 用它保持「浮动原点平移」与帧作用域自洽：帧内
    /// 坐标是权威值、不随世界平移变动，所以平移必须落在**坐标系**上。
    /// 帧内坐标保持不变正是本设计的要点——一次减法挪坐标系，不动动力学状态。
    ///
    /// # 为什么只动根帧（这里曾经是个真 bug）
    ///
    /// `origin` 是**相对父帧**的位移，所以 `position_in_root` 是把整条链加起来。
    /// 如果给**每一层**都加 `offset`，深度 `d` 的帧在根坐标里的位移就成了
    /// `d × offset`——实测一个深度 4 的帧，`recenter(1e9)` 之后 `origin_in_root`
    /// 变了 `-4e9` 而期望 `-1e9`。
    ///
    /// 只给根帧加，整条链的**和**才恰好变化 `offset`，与「刚体 translation 也加
    /// 了 offset」对得上。
    pub fn translate_all(&mut self, offset: Offset) {
        // 收集根帧集合（先读后写，避免边改边查）。
        let roots: Vec<FrameId> = self
            .frames
            .iter()
            .flatten()
            .filter(|f| f.parent.is_none())
            .map(|f| f.id)
            .collect();
        for slot in self.frames.iter_mut().flatten() {
            // 只动**根的直接子帧**：`origin` 是相对父帧的位移，而
            // `position_in_root` 沿链求和且**不含根帧**。给每层都加会得到
            // `d × offset`；给根帧加则完全无效（根的 origin 从不被应用）。
            // 只有「每条链恰好加一次、且加在最浅的可移位帧上」才正确。
            if let Some(parent) = slot.parent
                && roots.contains(&parent)
            {
                slot.origin += offset;
            }
        }
    }

    /// 设 `id` 帧的原点为若干质量点的**质量加权质心**（多恒星标定点，[ADR-0054]）。
    ///
    /// `members` 是 `(`在 `id` 的父帧里表达的坐标`, 质量)`。新原点取
    ///
    /// ```text
    /// origin = Σ mᵢ·rᵢ / Σ mᵢ
    /// ```
    ///
    /// 于是「谁绕谁」不必回答：两颗恒星都相对同一个点标定。用父帧坐标而不是根帧
    /// 坐标，是因为质心必须落在**本级尺度**上——`1e26` 处算质心会把 `1e16` 的
    /// 间距整个抹掉（[ADR-0049] 同一条算术）。
    ///
    /// 返回 `false`（且不动原点）：帧不存在、`members` 为空、任一坐标/质量非有限、
    /// 总质量非正。
    ///
    /// [ADR-0054]: ../../../../../docs/adr/0054-cosmos-frame-hierarchy.md
    /// [ADR-0049]: ../../../../../docs/adr/0049-reference-frame-graph.md
    pub fn set_barycenter(&mut self, id: FrameId, members: &[(Vector, f64)]) -> bool {
        if members.is_empty() {
            return false;
        }
        let mut total_mass = 0.0f64;
        let mut weighted = Vector::ZERO;
        for (pos, mass) in members {
            let (px, py, pz) = (pos.x, pos.y, pos.z);
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                return false;
            }
            if !mass.is_finite() || *mass <= 0.0 {
                return false;
            }
            total_mass += *mass;
            // 逐项乘加，顺序固定 → 同一组输入永远给出同一位置（确定性）。
            weighted += *pos * *mass;
        }
        if !total_mass.is_finite() || total_mass <= 0.0 {
            return false;
        }
        self.set_origin(id, Offset::from_vector(weighted / total_mass))
    }
}
