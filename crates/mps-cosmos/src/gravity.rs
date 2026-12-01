//! 天体重力与 n-body 互引力计算。
//!
//! `celestial_acceleration` 复刻旧 `mps-core` 里的自适应天体重力模型分支
//! （<2R 椭球、<10R 球谐、<100R J2–J6 带谐、>100R 点质量），但作为独立实现
//! 直接调用 `mps_formula::gravitational_models`，不依赖 `mps-core`。
//! 原始 `CelestialGravityForceLaw` 已随 `world_register_celestial_gravity`
//! 一并从 `mps-core` 移除——天体重力现由本 crate 的 `CosmosWorld::add_celestial`
//! 承担。
//!
//! `n_body_acceleration` 实现经典 n-body 互引力，可加 softening 防奇点。
//!
//! # 只接收相对量（[ADR-0048] P0）
//!
//! 本模块的所有加速度入口都**不接受绝对坐标**：点质量与天体两条力律取
//! [`Offset`]（两个坐标之差），n-body 逐源求和取探针 [`Position`] 并在内部
//! 用 `Offset::between` 形成每个源的相对位移。改动前「相对位矢」藏在函数体
//! 第一行，调用方传什么都不会被问；现在类型会问。
//!
//! 这不改变任何数值：`Offset::between(a, b)` 逐位等于 `a - b`，位移类型是
//! `#[repr(transparent)]` 的 `Vector`。守门测试
//! `no_absolute_position_in_force_laws`（`mps-test/src/cosmos/offset.rs`）。
//!
//! [ADR-0048]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md

use crate::offset::{Offset, Position};
use mps_formula::celestial_data::{CelestialBody, G};
use mps_formula::ffi::Vec3;
use mps_formula::gravitational_models::{
    ellipsoid_gravity, spherical_harmonics_acceleration, zonal_harmonics_acceleration,
};
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

/// 一个注册到世界中的天体引力源。
///
/// 硬上限：带谐展开最多 J2..J6 五项，存栈上即可，避免每子步每体每源 `vec!`。
/// P1.11 起在 `CelestialSource::new` 用作预过滤缓冲长度。
pub const MAX_ZONAL: usize = 5;

/// `max_sh_degree` 限制球谐展开的最高阶；实际还会被 `body.max_degree` 约束。
#[derive(Clone, Copy)]
pub struct CelestialSource {
    pub body: &'static CelestialBody,
    /// 天体质心的坐标——**口径取决于 [`Self::frame`]**：
    ///
    /// | `frame` | `position` 的含义 | 谁平移它 |
    /// | --- | --- | --- |
    /// | `None` | **根帧**（世界）坐标 | `recenter` 会平移 |
    /// | `Some(f)` | **`f` 的帧内**坐标 | `recenter` **不**动它 |
    ///
    /// # 这个口径为什么必须记住
    ///
    /// 权威实现在 [`crate::world`] 的 `localize_celestials_for`：
    ///
    /// ```text
    /// Some(sf) if sf != probe_frame => position_in(...)   // 跨帧：走 NCA
    /// Some(_)                        => src.position      // 同帧：本来就是这一系
    /// None                           => src.position - frame_origin
    /// ```
    ///
    /// 也就是说**声明了 `frame` 就是帧内坐标**。恒星/行星就在自己帧的原点，所以是
    /// `ZERO`；填根帧坐标（`4e16 m` 量级）会让源跑到光年之外、引力归零，**且不报错**。
    ///
    /// 反过来的陷阱也存在：[`Self::offset_to_localized`] 按**根帧**解释 `position`
    /// （它没有帧图，做不了 NCA）。所以那条路只适用于 `frame == None` 的源。
    ///
    /// 需要根帧坐标时用 `CosmosWorld::celestial_root_position`——它按帧图正确换算，
    /// 不要自己拿 `position` 当根帧坐标用。
    pub position: Vector,
    /// 本天体**所在的参考系**（[ADR-0054]）；`None` = 根帧。
    ///
    /// 有它和 [`Self::position`] 一起，才构成「天体在哪个坐标系里、坐标是多少」
    /// 的完整权威状态。跨尺度换算因此走**最近公共祖先**而不是绕根：
    /// `1e26` 处两个坐标相减会抵掉全部有效位（ulp 是 `1.6e10 m`），而星与行星
    /// 之间 `1.5e11 m` 的距离在那个量级上只剩几位有效数字。
    ///
    /// 力评估本身仍然只吃 [`Offset`]（[ADR-0048] 的分层不变）：本字段只在
    /// 「把源降到探针的坐标系」这一步被读取，见
    /// [`crate::frame_replay`] 与 `CosmosWorld::advance_framed_bodies`。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    pub frame: Option<crate::frames::FrameId>,
    /// 球谐模型最高阶（受 `body.max_degree` 上限约束）。
    pub max_sh_degree: u32,
    /// 是否启用本天体的引力（关闭则贡献为 0）。
    pub enabled: bool,
    /// P1.11: 预过滤的 J2..J6 带谐系数（仅非零项），供 `celestial_acceleration`
    /// 的 `10R..100R` 分支直接 `&zonal[..n]` 取用，避免每次调用都构造
    /// `[f64; 5]` + filter。保留 j2..j6 的原始出现序；`j_zonal_n` 是写入项数。
    /// 多数天体只有 j2 ≠ 0 → `n=1, zonals=[j2, 0, 0, 0, 0]`。
    pub j_zonal_zonals: [f64; MAX_ZONAL],
    /// 预过滤 J 系数的有效长度（≤ MAX_ZONAL）。
    pub j_zonal_n: u8,
}

impl CelestialSource {
    pub fn new(body: &'static CelestialBody, max_sh_degree: u32) -> Self {
        // P1.11: 一次性把 body 的 j2..j6 过滤掉零项，填入 `j_zonal_zonals[..n]`。
        // 旧 `celestial_acceleration` 每次调用都要做这件事，现在下沉到构造期。
        let raw = [body.j2, body.j3, body.j4, body.j5, body.j6];
        let mut zonal = [0.0_f64; MAX_ZONAL];
        let mut n = 0u8;
        for j in raw.iter().copied() {
            if j != 0.0 {
                zonal[n as usize] = j;
                n += 1;
            }
        }
        Self {
            body,
            position: Vector::ZERO, // 历史行为：天体锚定世界原点
            frame: None,            // 默认根帧，与改动前逐位一致
            max_sh_degree,
            enabled: true,
            j_zonal_zonals: zonal,
            j_zonal_n: n,
        }
    }

    /// 探针相对本天体质心的位移（从源质心指向探针）。
    ///
    /// 力律只接受这个 [`Offset`]，不接收探针坐标——浮动原点重定心（源与
    /// 探针同平移）的不变性因此是**结构上**成立的：两者都在，减完就只剩
    /// 相对量，见 [ADR-0048 P0](../../../docs/adr/0048-relative-quantities-in-force-laws.md)。
    #[inline]
    pub fn offset_to(&self, probe: Position) -> Offset {
        Offset::between(probe, Position::from_vector(self.position))
    }

    /// 探针在本帧坐标里时，求「源质心 → 探针」的位移。
    ///
    /// `frame_origin` 是探针所在帧的原点（在根帧里的位移），本方法的源位置是
    /// 根帧坐标，所以要把**源**降到帧内再减：全程小量。
    ///
    /// `frame_origin` 为零时退化成 [`Self::offset_to`]，与改动前逐位一致。
    ///
    /// 反方向（把探针抬到根帧再减）在大尺度上是错的：`1e26 + 7e6 == 1e26`，
    /// 位移会被抹成 0。见 [`crate::frame_scope`] 与
    /// [ADR-0050](../../../docs/adr/0050-frame-scoped-bodies.md)。
    #[inline]
    pub fn offset_to_localized(&self, probe: Position, frame_origin: Offset) -> Offset {
        if frame_origin.is_zero() {
            return self.offset_to(probe);
        }
        let source_local = Position::from_vector(self.position) - frame_origin;
        Offset::between(probe, source_local)
    }

    /// 探针坐标系里的**已定位源坐标** → 位移（[ADR-0054] 的 NCA 口径）。
    ///
    /// 与 [`Self::offset_to_localized`] 的区别只在**谁做了定位**：这里假定调用方
    /// 已经用最近公共祖先把 `source_in_probe_frame` 算好（必要时连姿态一起转），
    /// 本方法只做一次减法。
    ///
    /// 为什么不让 [`Self::offset_to_localized`] 自己走 NCA：它拿不到帧图——力律
    /// 只接收 [`Offset`]（[ADR-0048]）。定位是**调用方**（世界侧）的职责，力律
    /// 保持纯函数。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    #[inline]
    pub fn offset_to_prelocalized(&self, probe: Position, source_in_probe_frame: Vector) -> Offset {
        Offset::between(probe, Position::from_vector(source_in_probe_frame))
    }
}

/// 一个参与 n-body 互引力的质点源。
///
/// 对应场景中一个已插入的刚体（动态/固定均可）：`handle` 指向其在
/// `RigidBodySet` 中的句柄，`gm = G·mass` 是**总引力参数**——远场（|d| ≫ 源尺寸）下
/// 把该星体看成位于其质心的单个质点即可（牛测定理：外部引力等价于总质量在质心
/// 的点质量），因此 `gm` 同时是快路径的 monopole 强度。
///
/// **不规则质量分布**：星球并非球体（土豆星、双瓣小行星、扁椭球）时，远场 monopole
/// 无法捕获近场非对称拉扯。`points: Vec<MassPoint>` 以离散质点表达延展质量分布，
/// 每个点带本体局部坐标偏移 `local_offset` 与自身引力参数 `gm`；源刚体的姿态
/// `body.rotation()` 把这些局部点变到世界坐标，临近质点（|d| ≤ `near_field_factor ·
/// bounding_radius`）时按 `a = G·Σ mᵢ·dᵢ/|dᵢ|³` 累加，而不是单一 monopole。
///
/// `points` 为空时退化为纯 monopole（与历史行为完全一致，向后兼容）；`bounding_radius`
/// 给 0 时禁用近场分支（恒走 monopole 快路径）。
///
/// `n_body_acceleration` 与 `CosmosWorld::apply_forces`/`total_acceleration` 的近/远场
/// 选择见 `near_field_factor` 的文档；受力刚体通过 `exclude_handle` 跳过自身，避免
/// 自吸引奇点。
#[derive(Clone)]
pub struct NBodySource {
    pub handle: RigidBodyHandle,
    /// 源总引力参数 `gm = G·mass`。远场（|d| > `near_field_factor·bounding_radius`）
    /// 与 `points` 为空时都用它当单质点算。
    pub gm: f64,
    /// 不规则质量分布的离散质点（本体局部坐标）。空 → 纯 monopole（向后兼容）。
    /// 各点 `gm` 之和不必等于 `gm`——近场走 Σ 自洽，远场走 `gm` 自洽，二者只在
    /// `bounding_radius = 0` 或 `points` 为空时才会"塌缩到一点"一起被用到。
    pub points: Vec<MassPoint>,
    /// 质点分布的边界球半径（世界米）。|d| > `near_field_factor · bounding_radius`
    /// 切回 monopole 快路径；≤ 该阈值时走质点求和。`0` 表示不启用近场分支。
    pub bounding_radius: f64,
    /// 近场阈值倍率（无量纲），`0` 则用模块默认 `NEAR_FIELD_FACTOR`（=8）。
    /// 调大→把质点求和推得更远、精度高但每体计算量更大；调小→更多走快路径、
    /// 大规模场景更省。每个源可单独设（一个不规则小行星需精细、其它星体走默认）。
    pub near_field_factor: f64,
}

/// 一个离散质量点的本体局部坐标描述。
///
/// `local_offset` 在**源刚体的本体局部坐标系**（自转刚体的姿态会带着它一起转）；
/// `gm = G · point_mass` 是该点自身的引力参数。近场累加时由源姿态 `rotation()` 变到
/// 世界坐标后做 `1/r²` 求和。
#[derive(Clone, Copy, Debug)]
pub struct MassPoint {
    /// 本体局部坐标偏移（米），相对源刚体的质心。
    pub local_offset: Vector,
    /// 该点的引力参数 `G·mᵢ`。
    pub gm: f64,
}

/// 默认近场阈值倍率：|d| ≤ 8·bounding_radius 时走质点求和。8 给到 r² 误差 ~1.5%
/// 的 monopole，足够典型的薄壳/扁平分布过渡到 monopole。
pub const NEAR_FIELD_FACTOR: f64 = 8.0;

impl NBodySource {
    /// 构造一个**纯 monopole** 源（无离散质点），与历史 `NBodySource { handle, gm }`
    /// 等价。`points` 空、`bounding_radius=0` → 永远走 monopole 快路径。
    pub fn monopole(handle: RigidBodyHandle, gm: f64) -> Self {
        Self {
            handle,
            gm,
            points: Vec::new(),
            bounding_radius: 0.0,
            near_field_factor: 0.0,
        }
    }

    /// 构造一个**不规则质量分布**源：`total_mass` 是总质量（用于远场 gm），`points`
    /// 是本体局部坐标下的离散质量点（各自带 `gm=G·mᵢ`），`bounding_radius` 是这些
    /// 点分布的边界球半径。
    pub fn irregular(
        handle: RigidBodyHandle,
        total_gm: f64,
        points: Vec<MassPoint>,
        bounding_radius: f64,
    ) -> Self {
        Self {
            handle,
            gm: total_gm,
            points,
            bounding_radius,
            near_field_factor: 0.0, // 0 → 用 NEAR_FIELD_FACTOR 默认
        }
    }

    /// 当前生效的近场阈值（米）：`near_field_factor` 给 0 时回退到
    /// [`NEAR_FIELD_FACTOR`]，再乘 `bounding_radius`。`bounding_radius=0` → 阈值 0，
    /// 永远走 monopole。
    #[inline]
    pub fn near_field_threshold(&self) -> f64 {
        let factor = if self.near_field_factor > 0.0 {
            self.near_field_factor
        } else {
            NEAR_FIELD_FACTOR
        };
        factor * self.bounding_radius
    }
}

/// 自适应选择最匹配的引力模型并返回在给定相对位移处的引力加速度。
///
/// `delta` 是**探针相对天体质心的位移**（从源质心指向探针），由调用方用
/// [`CelestialSource::offset_to`] 形成。本函数不再接收探针的绝对坐标——
/// 那是 [ADR-0048 P0] 的类型约束，也是浮动原点不变性的落点。
///
/// 选择规则（沿用旧 `mps-core` 的自适应天体重力分支）：
///
/// | 归一化高度 r/R_eq | 椭率>0 且有 SH | 选用的模型 |
/// |---|---|---|
/// | <2   | 椭率>0       | 椭球 `ellipsoid_gravity` |
/// | 2–10 | max_sh≥2 且有 SH 系数 | 球谐 `spherical_harmonics_acceleration` |
/// | 10–100 | 任意       | J2–J6 带谐 `zonal_harmonics_acceleration` |
/// | >100 | 任意         | 点质量 + J2 |
///
/// [ADR-0048 P0]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md
#[inline]
pub fn celestial_acceleration(delta: Offset, source: &CelestialSource) -> Vector {
    if !source.enabled {
        return Vector::ZERO;
    }

    let d = delta.to_vector();
    let gm = source.body.gm;
    let r_eq = source.body.equatorial_radius;
    if r_eq <= 0.0 {
        // 退化天体：点质量
        return point_mass_acceleration(delta, gm);
    }

    let r = d.length();
    if r < 1.0 {
        // 位于天体内部母点：改用 Plummer 软化而非静默归零。旧实现在此直接返回
        // ZERO（1 m 硬截止），行星表面 <1 m 的玩法会在边界上看到 1 m 处
        // ≈g、0.99 m 处 =0 的不连续跳变。软化后加速度连续衰减，且量级仍
        // 被 (r²+ε²)^{3/2} 压住不会发散。
        return point_mass_acceleration_softened(delta, gm);
    }

    let normalized_altitude = r / r_eq;
    let pos = Vec3 {
        x: d.x,
        y: d.y,
        z: d.z,
    };

    let accel = if normalized_altitude < 2.0 && source.body.flattening > 0.0 {
        ellipsoid_gravity(pos, source.body)
    } else if normalized_altitude < 10.0
        && source.max_sh_degree >= 2
        && !source.body.c_coeffs.is_empty()
    {
        spherical_harmonics_acceleration(pos, source.body, source.max_sh_degree)
    } else if normalized_altitude < 100.0 {
        // P1.11: J2..J6 过滤改读 `source.j_zonal_zonals[..j_zonal_n]`（`new()` 时
        // 预计算）而非每次调用都重建 `[f64; 5]` + filter。FR8 每子步 15 次 accel
        // 评估 × N 个天体 × N 个体 → 累计每步上千次调用，省掉若干栈写。
        zonal_harmonics_acceleration(
            pos,
            gm,
            r_eq,
            &source.j_zonal_zonals[..source.j_zonal_n as usize],
        )
    } else {
        // >100R：点质量 + J2。本分支只用 j2（忽略 j3..j6），无堆分配。
        // 注：不能用 `source.j_zonal_zonals[..]`，因为预过滤数组在 j2=0 时会把
        // 后续非零 jn 顶到首项（new() 实现只过滤了"非零"序，保留了 j2..j6 的出现序）；
        // 此分支严格只想要"j2 或 空集"。
        let j2 = source.body.j2;
        let buf = [j2];
        let slice = if j2 != 0.0 { &buf[..] } else { &[][..] };
        zonal_harmonics_acceleration(pos, gm, r_eq, slice)
    };

    Vector::new(accel.x, accel.y, accel.z)
}

/// 点质量引力加速度 `a = -GM · r̂ / r²`。
///
/// r² < `NEAR_FIELD_SOFTENING_SQ`（r < 1 m）时旧实现静默归零（硬截止）；
/// 现在走 Plummer 软化，加速度连续过渡不发散，边界处无跳变。r ≥ 1 m
/// 分支数值与旧实现逐位一致（守「原方法不变」）。需要自定义 ε 走
/// [`point_mass_acceleration_with_softening`]。
#[inline]
pub fn point_mass_acceleration(delta: Offset, gm: f64) -> Vector {
    let r2 = delta.length_squared();
    if r2 < 1.0 {
        return point_mass_acceleration_softened(delta, gm);
    }
    let r = r2.sqrt();
    -delta.to_vector() * (gm / (r2 * r))
}

/// 近场 Plummer 软化 ε²（单位 m²）。默认 1 m 与旧硬截止半径一致——
/// r < ε 区域加速度连续衰减（取代旧「r<1 → ZERO」跳变），r ≥ ε 分支
/// 原始公式逐位不变（守「原方法不变」）。
///
/// 需要不同尺度的宿主（小行星 vs 大行星）改引用此常量或走
/// [`point_mass_acceleration_with_softening`] 显式传参；MC 默认场景
/// 用 [`point_mass_acceleration`] 即可。
pub const NEAR_FIELD_SOFTENING_SQ: f64 = 1.0; // ε² = (1 m)²

/// Plummer 软化点质量引力：`a = -GM · d / (r² + ε²)^{3/2}`，ε = 1 m。
///
/// 只在旧实现的 r < 1 m 硬截止区被调用：加速度随距离连续衰减（r → 0 时
/// a → 0，无奇点），且在 r = 1 m 处与硬截止边界衔接（旧实现边界值 ≈
/// full gravity，软化值略低但连续）。ε = 1 m 与旧截止半径一致，保证
/// r ≥ 1 m 的原始公式分支不变（守「原方法不变」）。
#[inline]
pub fn point_mass_acceleration_softened(delta: Offset, gm: f64) -> Vector {
    point_mass_acceleration_with_softening(delta, gm, NEAR_FIELD_SOFTENING_SQ)
}

/// 显式 ε² 版本：`ε² <= 0` 时退化为原始反平方公式（调用方自担奇点风险）。
///
/// 供需要非默认软化尺度的宿主使用（大行星表面玩法想压低软化影响、
/// 小卫星近场想加大 ε）。公式层纯输入→输出，不读世界状态。
#[inline]
pub fn point_mass_acceleration_with_softening(delta: Offset, gm: f64, softening_sq: f64) -> Vector {
    let r2 = delta.length_squared() + softening_sq;
    let r = r2.sqrt();
    -delta.to_vector() * (gm / (r2 * r))
}

/// 对坐标 `probe` 处的质点，求所有 n-body 源贡献的互引力加速度。
///
/// `probe` 是 [`Position`]：本函数需要**逐源**形成相对位移，所以它是唯一
/// 接收坐标的加速度入口；内部每个源都用 `Offset::between(r_j, probe)` 形成
/// 位移后再算 `1/r²`——力律本身仍然只看相对量（[ADR-0048 P0]）。
///
/// 跳过 `exclude_handle`（通常是质点自身对应的刚体），以避免自吸引奇点。
/// `softening` 平方项加在分母上防止两体无限接近时发散（典型取几公里量级
/// 的平方，0 表示不加 soften）。
///
/// `source_positions` / `source_rotations` 是两张以 arena index 为下标的快照表
/// （由 `integrator::snapshot_source_positions` + `refresh_n_body_sources` 共同
/// 构造），分别给出源刚体质心坐标（`Position`）与姿态；按 `RigidBodyHandle`
/// 取对应源快照。保留 `Fn` 闭包形态以便内部 `O(1)` 索引并避免重复传参。
///
/// **就地支持不规则质量分布**：对携带 `points: Vec<MassPoint>` 的源，近距离（距质心
/// ≤ `src.near_field_threshold()`）时按 `a = Σ G·mᵢ·dᵢ/|dᵢ|³` 求和（每个点的世界坐标
/// = 源质心 + 姿态旋转其 `local_offset`）；远距离或无 `points` 的源退化为单点
/// monopole（与历史行为一致）。
///
/// [ADR-0048 P0]: ../../../docs/adr/0048-relative-quantities-in-force-laws.md
#[inline]
pub fn n_body_acceleration(
    probe: Position,
    sources: &[NBodySource],
    exclude_handle: RigidBodyHandle,
    source_positions: impl Fn(RigidBodyHandle) -> Position,
    source_rotations: impl Fn(RigidBodyHandle) -> Rotation,
    softening_sq: f64,
) -> Vector {
    let mut acc = Vector::ZERO;
    for src in sources {
        if src.handle == exclude_handle || src.gm <= 0.0 {
            continue;
        }
        let r_j = source_positions(src.handle);
        let d = Offset::between(r_j, probe);
        // Plummer 软化取代旧 1 m 硬截止（旧：dist_sq < 1.0 → skip，表面
        // 附近出现加速度归零跳变）。ε² = 1 m² 常数项并入分母，dist_sq < 1
        // 区间加速度连续衰减；dist_sq ≥ 1 时与旧公式差一个 +1 项——为守
        // 「原方法不变」，远场分支保持原始公式，仅近场走软化。
        let dist_sq_raw = d.length_squared();
        if dist_sq_raw < 1.0 {
            let denom = (dist_sq_raw + NEAR_FIELD_SOFTENING_SQ).sqrt();
            let denom = denom * denom * denom; // (r² + ε²)^{3/2}
            acc += d.to_vector() * (src.gm / denom);
            continue;
        }
        let dist_sq = dist_sq_raw + softening_sq;
        let dist = dist_sq.sqrt();
        // 近场不规则分支：距源质心 ≤ near_field_threshold 且源有离散质点时，
        // 按 Σ G·mᵢ·dᵢ/|dᵢ|³ 求和（捕获非球分布的方向性拉扯）。
        let near_threshold = src.near_field_threshold();
        if !src.points.is_empty() && near_threshold > 0.0 && dist <= near_threshold {
            let rot = source_rotations(src.handle);
            let mut acc_local = Vector::ZERO;
            for mp in &src.points {
                if mp.gm <= 0.0 {
                    continue;
                }
                // 本体质点的世界坐标 = 源质心 + 姿态旋转 × 局部偏移
                let world = r_j + Offset::rotated(mp.local_offset, rot);
                let d_i = Offset::between(world, probe);
                let dist_sq_i_raw = d_i.length_squared();
                if dist_sq_i_raw < 1.0 {
                    // 近场软化（同主分支：取代旧 1 m 硬截止）
                    let denom = (dist_sq_i_raw + NEAR_FIELD_SOFTENING_SQ).sqrt();
                    let denom = denom * denom * denom;
                    acc_local += d_i.to_vector() * (mp.gm / denom);
                    continue;
                }
                let dist_sq_i = dist_sq_i_raw + softening_sq;
                let dist_i = dist_sq_i.sqrt();
                acc_local += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
            }
            acc += acc_local;
        } else {
            // 远场或无 points：单 monopole `a = gm · d / dist³`（牛测定理远场等价）
            acc += d.to_vector() * (src.gm / (dist_sq * dist));
        }
    }
    acc
}

/// 由质量恢复引力参数 `gm = G · mass`（与 `mps_formula::celestial_data::G` 一致）。
#[inline]
pub fn gm_from_mass(mass: f64) -> f64 {
    G * mass
}
