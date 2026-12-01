//! `CosmosWorld` — 基于 `rapier3d-f64` 的太空物理场景。
//!
//! 仿 [`mps_core::rapier::world::PhysicsWorld`] 的字段布局，但去掉 C ABI /
//! 共享 arena / 力律登记表 / 事件钩子，仅保留太空演练所需的 rapier 后端
//! 加上：
//! - 一组注册的天体引力源（[`CelestialSource`]）
//! - 一组参与 n-body 互引力的动态质点源（[`NBodySource`]）
//! - 可选环境扰动力（大气阻力、太阳光压）的 per-body 配置
//!
//! 推进循环 [`CosmosWorld::step`]：在每个物理子步之前，对所有动态刚体
//! 累加「天体引力 + n-body 互引力 + 环境扰动力」的合**力**（加速度 × 质量），
//! 然后交给 `PhysicsPipeline::step` 完成 Rapier 的常规积分/约束求解。

use crate::frame_scope::FrameScope;
use crate::frames::{FrameError, FrameId};
use crate::gravity::{CelestialSource, NBodySource, celestial_acceleration, gm_from_mass};
use crate::offset::{Offset, Position};
use crate::orbit::BodyState;
use crate::perturbation::{
    atmospheric_drag_force, dynamical_friction_force, solar_pressure_force,
    solar_wind_pressure_force,
};
use mps_formula::astrophysics::{hill_sphere_radius, roche_limit_report};
use mps_formula::celestial_data::{AU, CelestialBody, G, MOONS, Moon};
use mps_formula::ffi::RocheLimitReport;
use rapier3d::math::Pose;
use rapier3d::prelude::RigidBodyType;
use rapier3d::prelude::{
    BroadPhaseBvh, CCDSolver, ColliderHandle, ColliderSet, ImpulseJointSet, IntegrationParameters,
    IslandManager, MultibodyJointSet, NarrowPhase, PhysicsPipeline, RigidBodyBuilder,
    RigidBodyHandle, RigidBodySet, Rotation, Vector,
};
use rayon::prelude::*;

/// §6：64B cache-line 对齐的 `(Vector, f64)` SOA 表（`scratch_source_pos_gm`）。
/// 热路径（全 monopole 远场）只读这张连续表，首元素 64B 对齐可减少大 M 场景的
/// unaligned load 罚分。零 bit-identical 风险（只改分配对齐，不动数据）。
///
/// stable 下 `allocator_api`（自定义 `Allocator`）未稳定，故手写对齐分配：委托
/// `std::alloc`，把任意请求的 align 抬到 64 的倍数；`reserve` 增长时同样走对齐分配。
/// 所有元素都是 `Copy`（`Vector`=`DVec3`、`f64`），`Drop` 无需逐元素析构。
pub(crate) struct AlignedPosGm {
    ptr: std::ptr::NonNull<(Vector, f64)>,
    len: usize,
    cap: usize,
}

impl AlignedPosGm {
    pub(crate) fn new() -> Self {
        // 空缓冲：ptr 用 dangling 占位（len=cap=0，永不解引用），首次 `reserve` 才分配。
        Self {
            ptr: std::ptr::NonNull::dangling(),
            len: 0,
            cap: 0,
        }
    }

    /// 保证容量 ≥ `len + additional`，不足时按 64B 对齐几何增长。
    pub(crate) fn reserve(&mut self, additional: usize) {
        let need = self.len + additional;
        if need <= self.cap {
            return;
        }
        let new_cap = (self.cap * 2).max(need).max(8);
        let new_layout = Self::layout(new_cap);
        let new_ptr = if self.cap == 0 {
            unsafe { std::alloc::alloc(new_layout) }
        } else {
            let old_layout = Self::layout(self.cap);
            unsafe {
                std::alloc::realloc(self.ptr.as_ptr() as *mut u8, old_layout, new_layout.size())
            }
        };
        if new_ptr.is_null() {
            std::alloc::handle_alloc_error(new_layout);
        }
        self.ptr = std::ptr::NonNull::new(new_ptr as *mut (Vector, f64)).unwrap();
        self.cap = new_layout.size() / std::mem::size_of::<(Vector, f64)>();
    }

    pub(crate) fn clear(&mut self) {
        self.len = 0;
    }

    pub(crate) fn push(&mut self, v: (Vector, f64)) {
        if self.len == self.cap {
            self.reserve(1);
        }
        unsafe { self.ptr.as_ptr().add(self.len).write(v) };
        self.len += 1;
    }

    pub(crate) fn as_slice(&self) -> &[(Vector, f64)] {
        unsafe { std::slice::from_raw_parts(self.ptr.as_ptr(), self.len) }
    }

    #[allow(dead_code)]
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// 把 `len` 个元素的布局抬到 64B 对齐。
    fn layout(cap: usize) -> std::alloc::Layout {
        std::alloc::Layout::array::<(Vector, f64)>(cap)
            .expect("AlignedPosGm capacity overflow")
            .align_to(64)
            .expect("align_to(64) must succeed")
            .pad_to_align()
    }
}

impl std::fmt::Debug for AlignedPosGm {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AlignedPosGm")
            .field("len", &self.len)
            .field("cap", &self.cap)
            .finish()
    }
}

impl Drop for AlignedPosGm {
    fn drop(&mut self) {
        if self.cap == 0 {
            return;
        }
        let layout = Self::layout(self.cap);
        unsafe { std::alloc::dealloc(self.ptr.as_ptr() as *mut u8, layout) };
    }
}

/// 单刚体的环境扰动配置。
#[derive(Clone, Copy, Debug)]
pub struct PerturbationConfig {
    /// 大气阻力系数 Cd。
    pub drag_coefficient: f64,
    /// 迎风截面积（m²）。
    pub area: f64,
    /// 是否施加该天体的大气阻力。需配合 `central_body` 设置才能取密度。
    pub enable_drag: bool,
    /// 光压系数 Cr。
    pub reflectivity: f64,
    /// 受光截面积（m²）。
    pub optical_area: f64,
    /// 是否施加太阳光压。
    pub enable_solar: bool,
    /// 太阳风质子数密度（n / m³），典型 5e6（1 AU 处静态太阳风）。
    pub solar_wind_proton_density: f64,
    /// 太阳风整体速度（m/s），典型 400–800。
    pub solar_wind_speed: f64,
    /// 迎风（太阳风方向）有效面积（m²）。
    pub solar_wind_area: f64,
    /// 是否施加太阳风动压。
    pub enable_solar_wind: bool,
    /// 背景介质密度（kg/m³），用于 Chandrasekhar 动力学摩擦。
    pub friction_background_density: f64,
    /// 库仑对数 ln Λ，典型 2–10。
    pub friction_coulomb_log: f64,
    /// 是否施加动力学摩擦。
    pub enable_dynamical_friction: bool,
    /// 是否对光压/太阳风施加日食（阴影锥）衰减。遮挡体 = `central_body`（位于世界
    /// 原点，半径 `equatorial_radius`）；光源 = `sun_position`。默认关闭 → 现有光压/
    /// 太阳风输出逐位不变（满足「原方法不变」铁律）。开启后航天器进入中心体本影时
    /// 力衰减为 0、半影内按几何线性过渡。纯几何，不改非日食场景行为。
    pub enable_eclipse: bool,
    /// 是否施加 Hut (1981) 平衡潮自旋同步力矩（潮汐演化：自旋同步化）。默认关闭
    /// → 现有输出逐位不变。开启需 `central_body` 作潮汐伴星（无伴星则静默跳过）。
    pub enable_tidal: bool,
    /// 潮汐 Love 数 k2（无量纲），典型地球 0.299、月球 0.024、木卫 0.5+。
    pub love_number_k2: f64,
    /// 潮汐品质因子 Q（耗散），典型地球海潮 12、固体地球 ~100+、月球 ~30。
    pub tidal_q: f64,
    /// 被潮体半径（m），用于力矩强度 `R⁵` 标度。
    pub tidal_radius: f64,
}

impl Default for PerturbationConfig {
    fn default() -> Self {
        Self {
            drag_coefficient: 2.2,
            area: 0.0,
            enable_drag: false,
            reflectivity: 1.3,
            optical_area: 0.0,
            enable_solar: false,
            solar_wind_proton_density: 0.0,
            solar_wind_speed: 0.0,
            solar_wind_area: 0.0,
            enable_solar_wind: false,
            friction_background_density: 0.0,
            friction_coulomb_log: 0.0,
            enable_dynamical_friction: false,
            enable_eclipse: false,
            enable_tidal: false,
            love_number_k2: 0.299,
            tidal_q: 12.0,
            tidal_radius: 0.0,
        }
    }
}

/// 补算（catch-up）的步数上限（[ADR-0057]）。
///
/// 超长缺口会退化成大步长、精度下降：这条路径服务的是「离线补齐几小时/几天」，
/// 真正跨月跨年的传播应当走解析模型，而不是逐 dt 硬跑。
///
/// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
pub const MAX_CATCH_UP_STEPS: u32 = 4096;

/// 时间戳的分辨率：每秒多少**微秒**（[ADR-0057]）。
///
/// 时间戳用 `i64` 而不是 `f64`：`f64` 在 `t ≈ 1e12 s`（约 3 万年）处的 ulp 已经有
/// `1.2e-4 s`，再往后连毫秒都表示不准——而时间戳是**档案的一部分**，它一旦丢精度，
/// 「这个域落后了多少」就永远算不清。整数刻度没有这个问题。
///
/// 单位取微秒是两个约束的交点：`i64` 微秒覆盖约 ±292 000 年（宇宙尺度够用），
/// 而纳秒只有 ±292 年（一次银河系模拟的时长就能溢出）。
///
/// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
pub const TIME_MICROS_PER_SEC: i64 = 1_000_000;

/// 秒（`f64`）→ 时间戳刻度（`i64` 微秒），四舍五入并饱和。
///
/// `dt` 本来就是浮点，所以**这一步**必然有一次舍入；但时间戳本身是整数累加，
/// 误差不会随时间放大（每步 ≤ 0.5 µs 且相互独立，不像浮点累加那样单向漂移）。
pub fn micros_from_seconds(seconds: f64) -> i64 {
    if !seconds.is_finite() {
        return 0;
    }
    let scaled = seconds * TIME_MICROS_PER_SEC as f64;
    if scaled >= i64::MAX as f64 {
        i64::MAX
    } else if scaled <= i64::MIN as f64 {
        i64::MIN
    } else {
        scaled.round() as i64
    }
}

/// 时间戳刻度（`i64` 微秒）→ 秒（`f64`）。只用于物理量计算，**不要**再存回去。
pub fn seconds_from_micros(micros: i64) -> f64 {
    micros as f64 / TIME_MICROS_PER_SEC as f64
}

/// 太空世界的配置。
#[derive(Clone, Debug)]
pub struct CosmosWorldConfig {
    /// 全局加速度锚（一般为 ZERO：太空场景无统一重力，引力由天体源贡献）。
    pub gravity: Vector,
    /// 积分步长（秒）。
    pub dt: f64,
    /// 约束求解迭代次数。
    pub solver_iterations: u32,
    /// CCD 子步数。
    pub ccd_substeps: u32,
    /// n-body 互引力的软化平方项（m²），避免两体无限接近时 1/r² 发散。
    ///
    /// 物理上引力的"硬截断"（`integrator.rs` 内 `dist_sq < 1.0` 跳过）只在距离
    /// <1m 时生效，对真实航天器间距永远不会触发；而两体近距离交会（如编队
    /// 飞行、对接接近）若 `softening_sq = 0`，1/r² 在数值上会瞬态冲高。
    /// 默认 `1e3` m²（约 31.6m 软化长度）——对千米级以上轨道间距无感，仅在
    /// 极近距离起到数值限幅。设为 `0.0` 则完全无软化（仅保留 1m 硬截断）。
    pub n_body_softening_sq: f64,
    /// n-body 中心天体（用于环境扰动力：大气密度/太阳方向参考）。
    /// 若为 `None` 则不施加基于中心天体的环境扰动。
    pub central_body: Option<&'static mps_formula::celestial_data::CelestialBody>,
    /// 轨道积分模式（默认走高阶辛积分器，长弧相位误差被压到 O(dt⁴)）。
    ///
    /// - [`OrbitIntegration::RapierForce`]：把合力用 `add_force` 喂给 rapier，
    ///   走 semi-implicit Euler。简单但长弧相位误差大（1s 步长一圈 LEO 漂~700km）。
    /// - [`OrbitIntegration::Verlet`]：天体引力 + n-body 互引力用 velocity-Verlet
    ///   显式积分直接写回 `translation`/`linvel`，rapier 只负责碰撞/约束/姿态。
    ///   2 阶辛，长弧相位误差随 dt² 收敛，每步 ~10⁻¹⁰ 能量误差。阻力/光压并入
    ///   加速度函数。
    /// - [`OrbitIntegration::Yoshida4`]：Yoshida 4 阶辛积子，3 级复合 leapfrog。
    ///   每步 ~10⁻¹⁴ 能量误差，相位误差随 dt⁴ 收敛。比 Verlet 每步多 2 次加速度
    ///   评估，但每步精度升两个量级，是默认模式。
    /// - [`OrbitIntegration::ForestRuth8`]：Forest–Ruth 8 阶辛积子，15 级 McLachlan
    ///   系数复合。每步 ~10⁻¹⁶ 能量误差（逼近 f64 极限）。算力需求约为 Verlet 的
    ///   15 倍，长弧高精导航适用。
    /// - [`OrbitIntegration::Yoshida4Kahan`] / [`ForestRuth8Kahan`]：在对应高阶
    ///   积子上叠加 Kahan 补偿累加位置/速度增量，把长弧（数千–数万步）里逐步
    ///   `r += v·dt` 的舍入积累从 ~√N·ε 降到 ~ε，长弧闭合精度再升 1–3 量级。
    pub orbit_integration: OrbitIntegration,
    /// 整步内部子步数：一次 `step(dt)` 内做 `substeps` 次小步积分，
    /// 每次 `dt/substeps` 秒。子步越多相位误差越小；1 内部子步即在 `dt` 内
    /// 走一整步（积子内部的级数由积子自身阶数定，不再切分）。
    /// 对所有非 `RapierForce` 模式生效。
    pub verlet_substeps: u32,
    /// 是否开启近心点自适应子步。开启后，当刚体进入中心天体近心点附近
    /// （`r < 2·r_eq`）时，按 `mps_formula::integrators::adaptive_step_size`
    /// 用一步误差估计 × `adaptive_tolerance` 动态加密子步；远心点仍走
    /// `verlet_substeps` 为主。默认关——对近圆轨道无感，椭圆/转移轨道可省算力。
    pub adaptive_substeps: bool,
    /// 自适应子步的目标单步相对误差。典型 `1e-9`。仅 `adaptive_substeps=true`
    /// 时生效。
    pub adaptive_tolerance: f64,
    /// 中心天体引力的相对论后牛顿（1PN/2PN）修正。
    ///
    /// 近地轨道 1PN 量级 ~10⁻⁹，多数场景无感；高轨/近日接近过心点场景下
    /// 相位修正显著可观测。默认 `None`。
    pub relativistic_correction: RelativisticCorrection,
}

/// 轨道积分模式。
///
/// 阶数与每步能量误差为典型量级（LEO 一圈），供选型参考；实际精度仍取决于
/// 子步数、轨道偏心率、扰动模型。所有非 `RapierForce` 模式都绕过 rapier 的力
/// 律，由 [`crate::integrator`] 显式积分写回 `translation`/`linvel`，rapier
/// 只跑碰撞/约束/姿态。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum OrbitIntegration {
    /// 用 rapier 的 `add_force` 路径走 semi-implicit Euler。1 阶，每步 ~10⁻⁵。
    /// 仅作为兼容/对照路径。
    RapierForce,
    /// 显式 velocity-Verlet（2 阶辛 leapfrog），每步 ~10⁻¹⁰。
    Verlet,
    /// Yoshida 4 阶辛积子（3 级复合 leapfrog），每步 ~10⁻¹⁴。默认。
    #[default]
    Yoshida4,
    /// Forest–Ruth 8 阶辛积子（15 级 McLachlan 系数），每步 ~10⁻¹⁶。
    ForestRuth8,
    /// Yoshida 4 + Kahan 补偿位置/速度长弧累加。
    Yoshida4Kahan,
    /// Forest–Ruth 8 + Kahan 补偿位置/速度长弧累加。
    ForestRuth8Kahan,
}

/// 中心天体引力相对论后牛顿修正模式。
///
/// 叠加在 `total_acceleration` 中心引力项之上；n-body 与扰动项不修正
/// （多体相对论模型算法复杂、物理意义弱，不在 cosmos 范围）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RelativisticCorrection {
    /// 不做相对论修正（默认）。
    #[default]
    None,
    /// 1PN 一阶后牛顿修正（近日点进动主导项）。
    OnePN,
    /// 2PN 二阶后牛顿修正（用于太阳系内高精度历表）。
    TwoPN,
    /// 1PN + 2PN 全修正。
    Full,
}

impl Default for CosmosWorldConfig {
    fn default() -> Self {
        Self {
            gravity: Vector::ZERO,
            dt: 1.0 / 60.0,
            solver_iterations: 4,
            ccd_substeps: 4,
            n_body_softening_sq: 1e3,
            central_body: None,
            orbit_integration: OrbitIntegration::default(),
            verlet_substeps: 1,
            adaptive_substeps: false,
            adaptive_tolerance: 1e-9,
            relativistic_correction: RelativisticCorrection::default(),
        }
    }
}

/// 太空物理世界。所有公开 API 自行管理内部 `RigidBodySet` 等。
///
/// 手写 `Clone`（而非 derive）因为 `PhysicsPipeline` 不实现 `Clone`——它是
/// 无状态的工作对象（每次 `step` 内部重建临时结构），克隆时用 `::new()`
/// 恢复即可。用途：场景快照/回滚（演练器 undo、Monte Carlo 多世界并行）。
/// 成本是深拷贝整个 body/collider set；超大规模场景应考虑 `Arc` 共享只读配置。
pub struct CosmosWorld {
    pipeline: PhysicsPipeline,
    gravity: Vector,
    integration_parameters: IntegrationParameters,
    islands: IslandManager,
    broad_phase: BroadPhaseBvh,
    narrow_phase: NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: ImpulseJointSet,
    multibody_joints: MultibodyJointSet,
    ccd_solver: CCDSolver,
    /// Upstream (rapier v0.36) soft-body set. mps-cosmos never creates soft
    /// bodies; `PhysicsPipeline::step` still takes a `SoftBodySet`, so this stays
    /// empty and exists only to satisfy the signature.
    upstream_soft_bodies: rapier3d::prelude::SoftBodySet,

    celestials: Vec<CelestialSource>,
    n_body_sources: Vec<NBodySource>,
    n_body_softening_sq: f64,
    central_body: Option<&'static mps_formula::celestial_data::CelestialBody>,

    /// per-body 环境扰动配置，按 handle 的 arena index 存储。
    perturbations: Vec<Option<PerturbationConfig>>,
    /// 太阳在世界中的位置（用于光压方向），默认放在原点。
    sun_position: Vector,
    /// 轨道积分模式（见 [`CosmosWorldConfig::orbit_integration`]）。
    orbit_integration: OrbitIntegration,
    /// Verlet 子步数。
    verlet_substeps: u32,
    /// 近心点自适应子步开关。
    adaptive_substeps: bool,
    /// 自适应子步目标误差。
    adaptive_tolerance: f64,
    /// 相对论修正模式。
    relativistic_correction: RelativisticCorrection,
    /// per-body Kahan 补偿累加态，按 arena index 存储。仅 `*Kahan` 积分模式下
    /// 使用，存 `(position_accum, velocity_accum)`；其它模式惰性保持空。
    kahan_state: Vec<Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>>,

    /// 显式积子路径的工作向量复用缓冲：存本子步要处理的动态体元组
    /// `(handle, pos, vel, mass, perturbation)`。每子步 `clear()` + `extend()`，
    /// 跨子步/跨帧复用同一分配，消除每帧每子步的 `Vec::with_capacity` 抖动。
    /// 在静态/固定刚体比例高、动态刚体数量稳定时收益明显。
    scratch_tasks: Vec<(
        RigidBodyHandle,
        Vector,
        Vector,
        f64,
        Option<PerturbationConfig>,
    )>,
    /// `collect_dynamic_tasks` 的「动态体 handle 列表」复用缓冲。每子步 `clear()`
    /// 后 `par_extend` 复用同块内存。原实现每子步 `self.scratch_tasks = collected`
    /// 会重新赋值成全新 `Vec`，导致每帧每子步多次堆分配，破坏 A1/A2「稳态零堆分配」
    /// 目标；现用本缓冲承接 handle 列表、再 `par_extend` 入 `scratch_tasks`，不再
    /// 新建或重新赋值。与 `scratch_tasks` 同生命周期、容量随工作集收敛。
    scratch_handles: Vec<RigidBodyHandle>,
    /// n-body 源位置快照复用缓冲：每子步 `clear()` + 按需写入，跨子步复用。
    scratch_source_positions: Vec<Vector>,
    /// SOA 紧凑表（`n_body_sources` 同序）：`(源世界位姿, gm)`。仅当
    /// `!has_irregular_sources`（全 monopole）时热循环读它代替逐源查
    /// `source_positions[src_idx]` + `src.gm`，提升缓存局部性。顺序与
    /// `n_body_sources` 完全一致 → 累加顺序不变 → **数值惰性（bit-identical）**。
    /// 含不规则源时该表不被使用，热循环走 `n_body_sources` 原路径。
    scratch_source_pos_gm: AlignedPosGm,
    /// n-body 源姿态快照复用缓冲（与 `scratch_source_positions` 同步写）：每子步
    /// 只刷一遍，供不规则质量分布的近场 `points` 变换用。
    /// `clear()` + 按 arena index 写入 `body.rotation()`，供不规则质量分布近场
    /// 分支把质点 `local_offset` 变到世界坐标。
    scratch_source_rotations: Vec<Rotation>,
    /// 带帧探针专用的**已定位** n-body 源位置表（与 `scratch_source_positions` 同长、
    /// 同索引），按探针帧用最近公共祖先降到该帧（[ADR-0054]）。
    ///
    /// 只在 `advance_framed_bodies` 里逐探针刷新；根帧路径永远读
    /// `scratch_source_positions`。两者分开存是必须的：根帧口径的表在 5 级链上
    /// 会把 `1e11 m` 的间距打成个位数有效数字（见 `prepare_frame_view`）。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    scratch_source_positions_local: Vec<Vector>,
    /// [`Self::scratch_source_positions_local`] 对应的 SOA 紧凑表（`n_body_sources`
    /// 同序），供全 monopole 热路径使用。
    scratch_source_pos_gm_local: AlignedPosGm,
    /// 带帧探针专用的**已定位**天体源坐标表（与 `celestials` 同序）。
    scratch_celestial_local: Vec<Vector>,
    /// 带帧探针专用的**已定位**太阳位置（太阳光压扰动用）。
    scratch_sun_local: Vector,
    /// 显式积分路径下，需把「挂在刚体上的 collider」位姿同步写回。P1.7 之前每步
    /// `collect()` 全部有 parent 的 collider 到 `Vec::new()` 抛弃——这里改为跨步
    /// 复用：`clear()` + push，消除每步堆分配。元素是 `(collider_handle, world_pose)`。
    scratch_collider_updates: Vec<(ColliderHandle, Pose)>,
    /// 跨子步复用的 Kahan 累加态快照缓冲：存 `explicit_substep` 3.5 段从
    /// `kahan_state` 拷出的 per-body `(kp, kv)`（Copy）。每子步 `clear()` +
    /// 重写，消除每子步 `Vec::with_capacity` 的堆分配抖动（稳态零分配）。
    kahan_src_buf: Vec<Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>>,
    /// 跨子步复用的并行预计算缓冫：存每体 `(a0, 高阶推进, Kahan 推进)` 三元组。
    /// 由 `scratch_tasks.par_iter()` 经 `Vec::par_extend` 原地复用同块内存，
    /// 消除每子步的 `Vec::with_capacity` + `collect()` 分配。
    advance_buf: Vec<(
        Vector,
        Option<(Vector, Vector)>,
        Option<(
            Vector,
            Vector,
            mps_formula::math::KahanVec3,
            mps_formula::math::KahanVec3,
        )>,
    )>,
    /// 本世界是否含有「不规则质量分布」n-body 源（带 `points` 且
    /// `near_field_threshold > 0`）。仅当存在这类源时，热循环 n-body 互引力的
    /// 近场 O(P) 分支才会被触发。由 `refresh_n_body_sources` 每次重算（纯只读
    /// 聚合，无额外分配）。`false` 时 `total_acceleration` 会跳过每个源的
    /// `!src.points.is_empty() && near_threshold > 0.0` 测试（全 monopole 的
    /// 常见路径），等价短路——该分支在 `false` 下本就不会触发，故数值惰性。
    has_irregular_sources: bool,

    /// 可选的共享内存 arena（Java→Rust 零拷贝命令通道 + Rust→Java 零拷贝
    /// 状态回读）。由 `create_shared_arena` 创建、随世界生命周期存在；`step`
    /// 在头部 drain Java 命令、尾部 flush body 槽。`None` 时不走 arena 路径。
    shared_arena: Option<Box<crate::arena::SharedArena>>,
    /// arena index（`bodies` 插入序号）→ 本世界 `RigidBodyHandle` 的映射。
    /// `bodies.len()` 变化时才增量重建（插入序稳定，故映射稳定）。
    arena_idx_map: Vec<RigidBodyHandle>,
    /// 上一次 `arena_idx_map` 重建时的 `bodies.len()`，用于判断是否需要重建。
    arena_idx_map_body_count: usize,
    /// drain 出的 per-arena-index 命令合力（AddForce），按 arena index 存储。
    /// 显式积子路径在 `explicit_substep` 里按 `命令力/质量` 折成附加加速度注入；
    /// RapierForce 路径在每个子步 `reset_forces` 之后重新施加（见
    /// `step_via_rapier_force`），否则命令力只在第一子步生效。每条 `step` 尾部清空。
    arena_cmd_forces: Vec<Option<Vector>>,
    /// drain 出的命令合力矩（AddTorque），key 与 `arena_cmd_forces` 相同（rapier
    /// 槽号）。RapierForce 路径每子步重新施加；显式路径不积分角运动，不消费。
    /// 每条 `step` 尾部清空。
    arena_cmd_torques: Vec<Option<Vector>>,

    /// 可选的星际无线电传播子世界。step 尾部自动推进（直接读本世界刚体位置）。
    radio: Option<crate::radio::RadioWorld>,

    /// 帧作用域（[ADR-0050](../../../docs/adr/0050-frame-scoped-bodies.md)）：
    /// 参考系图 + 每体的权威帧内状态。**空时零开销**——`is_active() == false`
    /// 时下面所有热路径走与改动前逐位相同的分支。
    frames: FrameScope,
    /// 宇宙时间戳（秒，自某个历元起的**仿真时间**；[ADR-0057]）。step(dt) 推进，
    /// 存档随域一起落盘，重载时据此判断「需要补多少」。
    ///
    /// 用 f64 而不是整数计数：dt 本来就是 f64，累积 f64 与「步数 × dt」在
    /// 长弧上会分叉，而档案里要的是**与世界同一个时间轴**。
    timestamp_micros: i64,
    /// 宇宙域的加载/卸载与状态缓存（[ADR-0056]）。域很少改变，所以它是**帧级**
    /// 静态数据，不进每体每步的热路径；只有 arena flush 会查一次「这体所在域是否
    /// 已卸载」。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    domains: crate::domain_registry::DomainRegistry,
}

/// 一次 `step` 的诊断结果。调用方原本只能靠 `step` 的静默 return 猜
/// "为什么没推进"，现在能直接判。
///
/// FFI 侧（`ffi::cosmos_world_step`）把本枚举压成一个 `i32`：`>0` = 推进毫秒数，
/// `-1` = 子步完成，`-2/-3/-4` = 三种 `Skipped`。**panic 兜底哨兵是 `i32::MIN`**
/// （`ffi::STEP_PANIC_SENTINEL`）——它不可能与任何合法编码混淆（旧实现复用
/// `-2`，panic 会被 ABI 解码成 `Skipped(NonFinite)` 静默吞掉）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StepResult {
    /// 正常推进了 `dt` 秒（RapierForce 路径下就是入参 dt；Verlet 路径下
    /// 是整步 dt，内部子步已自行处理）。
    Stepped(f64),
    /// 由于子步切分，被拆成 `n` 个 `dt/n` 秒小步完成（RapierForce 路径
    /// 下 `dt > MAX_STEP_DT` 时启用）。
    Substepped { substeps: u32, sub_dt: f64 },
    /// `dt` 非法（NaN / ≤0 / 超过单步上限），整步被跳过。
    Skipped(StepSkipReason),
}

/// `step` 跳过的原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StepSkipReason {
    /// `dt` 为 NaN 或无穷。
    NonFinite,
    /// `dt <= 0`。
    NonPositive,
    /// `dt` 超过单步安全上限（当前 10s，防止误把"一帧"当"一小时"喂进来
    /// 后让积分发散）。需要更长推进请用 `step_n` 或循环 `step`。
    TooLarge,
}

/// 单步允许的最大 dt（秒）。超过则 RapierForce 路径会做子步切分以保精度；
/// Verlet 路径由 `verlet_substeps` 控制子步，不受此上限约束。
const MAX_STEP_DT: f64 = 10.0;

/// [`CosmosWorld::auto_recenter_report`] 的结构化回执。
///
/// `executed = false` 时 `offset` 为 ZERO，但 `pivot_position` / `distance`
/// 仍然有效——宿主可以据此诊断「这次为什么没触发」（距离不够 / pivot
/// 无效时 pivot_position 为 ZERO、distance 为 0）。`pivot_handle` 是
/// `(index << 32 | generation)` 打包，与 JNI `long pivot` 约定一致。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoRecenterReport {
    /// 本次是否真的执行了重定位（世界全体平移）。
    pub executed: bool,
    /// 执行时的实际平移量（未执行为 ZERO）。所有绝对坐标 += offset。
    pub offset: Vector,
    /// pivot 打包句柄（原样带回，便于日志对账）。
    pub pivot_handle: u64,
    /// pivot 触发前位置（世界坐标，重定位**前**的值）。
    pub pivot_position: Vector,
    /// pivot 距原点距离（重定位**前**的值）。
    pub distance: f64,
}

impl CosmosWorld {
    pub fn new(config: CosmosWorldConfig) -> Self {
        let integration_parameters = IntegrationParameters {
            dt: config.dt,
            num_solver_iterations: config.solver_iterations as usize,
            max_ccd_substeps: config.ccd_substeps as usize,
            ..IntegrationParameters::default()
        };
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: config.gravity,
            integration_parameters,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            upstream_soft_bodies: rapier3d::prelude::SoftBodySet::new(),
            celestials: Vec::new(),
            n_body_sources: Vec::new(),
            n_body_softening_sq: config.n_body_softening_sq,
            central_body: config.central_body,
            perturbations: Vec::new(),
            sun_position: Vector::ZERO,
            orbit_integration: config.orbit_integration,
            verlet_substeps: config.verlet_substeps.max(1),
            adaptive_substeps: config.adaptive_substeps,
            adaptive_tolerance: config.adaptive_tolerance,
            relativistic_correction: config.relativistic_correction,
            kahan_state: Vec::new(),
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            radio: None,
            frames: FrameScope::new(),
            timestamp_micros: 0,
            domains: crate::domain_registry::DomainRegistry::new(),
        }
    }

    /// P2.18 / M5: shallow clone — copies the *configuration and parameters*
    /// (gravity, integration params, softening, central body ref, sun
    /// position, orbit-integration mode, substep settings, relativistic
    /// correction, kahan flag) but drops all runtime mutable body state
    /// (bodies, colliders, joints, celestials, n_body_sources,
    /// perturbations, kahan_state, scratch buffers).
    ///
    /// Produces an "all-parameters-copied, fresh-empty-physics-scene"
    /// world, suitable for:
    ///   - Rolling a parallel branch for Monte Carlo study
    ///   - Spawning an "advance-the-future-N-steps" overlay while keeping
    ///     the current world untouched (the predicted branch holds its
    ///     own bodies you can later `insert_body` into).
    ///   - Avoiding the ~5–10 ms deep-copy of a 1000-body `RigidBodySet`
    ///     that the full `Clone` impl pays when the caller never needs
    ///     to retain existing body geometry.
    ///
    /// Pipeline / islands / broad-phase / narrow-phase / ccd-solver are
    /// reset via `::new()` (mirroring the `Clone` impl's stance — these
    /// are stateless work objects rebuilt each `step`).
    ///
    /// **Warning**: `celestials` / `n_body_sources` are *not* preserved —
    /// callers must re-`add_celestial` / `add_n_body` on the shallow copy
    /// if those are still wanted (they reference body handles that would
    /// dangle once the body set is reset to empty anyway).
    pub fn clone_shallow(&self) -> Self {
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: self.gravity,
            integration_parameters: self.integration_parameters,
            islands: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            bodies: RigidBodySet::new(),
            colliders: ColliderSet::new(),
            impulse_joints: ImpulseJointSet::new(),
            multibody_joints: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            upstream_soft_bodies: rapier3d::prelude::SoftBodySet::new(),
            // celestials / n_body_sources intentionally dropped: see doc above.
            celestials: Vec::new(),
            n_body_sources: Vec::new(),
            n_body_softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            perturbations: Vec::new(),
            sun_position: self.sun_position,
            orbit_integration: self.orbit_integration,
            verlet_substeps: self.verlet_substeps,
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: self.relativistic_correction,
            kahan_state: Vec::new(),
            // scratch buffers always begin empty on a fresh world (P0.2 / P1.7).
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            radio: None,
            // 帧作用域绑在刚体句柄上，而 clone_shallow 明确丢弃全部刚体状态——
            // 留一份指向不存在体的帧内坐标只会让下一帧读到幽灵状态。
            frames: FrameScope::new(),
            timestamp_micros: 0,
            domains: crate::domain_registry::DomainRegistry::new(),
        }
    }

    /// 设太阳位置（光压方向参考）。
    pub fn set_sun_position(&mut self, pos: Vector) {
        self.sun_position = pos;
    }

    /// 创建共享内存 arena（Java 零拷贝命令通道 + 状态回读）。
    ///
    /// 一个世界最多一个 arena；已存在则原样保留（返回 `false`）。arena 容量
    /// 必须 >0 且不超过 [`crate::arena::MAX_ARENA_BODIES`] /
    /// [`crate::arena::MAX_ARENA_COMMANDS`]，且总分配 ≤ 256 MiB。`step` 会
    /// 自动 drain Java 写入的命令、并在尾部 flush body 槽供 Java 零拷贝读取。
    ///
    /// 返回 `true` 表示创建成功（`self.shared_arena` 现为 `Some`）。
    pub fn create_shared_arena(&mut self, max_bodies: u32, max_commands: u32) -> bool {
        if self.shared_arena.is_some() {
            return false;
        }
        match crate::arena::SharedArena::new(max_bodies, max_commands) {
            Some(arena) => {
                self.shared_arena = Some(Box::new(arena));
                self.arena_idx_map.clear();
                self.arena_idx_map_body_count = 0;
                true
            }
            None => false,
        }
    }

    /// 销毁共享 arena（若有的话）。`None` 时是 no-op。
    ///
    /// **Java 侧注意**：销毁前必须先释放/解映射映射该 arena 的 `MemorySegment`，
    /// 否则内存已释放而 Java 段仍指向它会造成 use-after-free。
    pub fn destroy_shared_arena(&mut self) {
        self.shared_arena = None;
    }

    /// 取 arena 基地址（无 arena 时返回 0）。供 FFI `cosmos_world_get_shared_arena_address`。
    pub fn shared_arena_address(&self) -> u64 {
        self.shared_arena.as_ref().map_or(0, |a| a.address())
    }

    /// 取 arena 总字节大小（无 arena 时返回 0）。供 FFI `cosmos_world_get_shared_arena_size`。
    pub fn shared_arena_size(&self) -> u64 {
        self.shared_arena.as_ref().map_or(0, |a| a.size() as u64)
    }

    /// Drain the arena command ring (Java→Rust) and apply each command to its
    /// target body.  Called at the top of every `step` when an arena exists.
    ///
    /// Rebuilds `arena_idx_map` (arena index → `RigidBodyHandle`) incrementally:
    /// rapier preserves insertion order, so the map only changes when the body
    /// count changes.  The command ring is SPSC (Java producer, Rust consumer);
    /// `drain_commands` reads `[0, cmd_write)`, dispatches each slot, and resets
    /// `cmd_write` to 0.
    fn drain_arena_commands(&mut self) {
        let arena = match &self.shared_arena {
            Some(a) => a,
            None => return,
        };
        let commands = arena.drain_commands();
        if commands.is_empty() {
            return;
        }

        // Rebuild the arena-index → handle map on every drain.
        //
        // Previously incremental, keyed off `bodies.len()`. Rapier's body set is
        // a slot arena: a remove-then-insert pair between two steps keeps the
        // length identical while changing which handle sits at which arena
        // index, so the reused map addressed the wrong bodies (and dead handles
        // made `bodies.get_mut` return `None`, dropping the command silently).
        // O(n), and only when the arena actually delivered commands.
        let n_bodies = self.bodies.len();
        self.arena_idx_map.clear();
        self.arena_idx_map.reserve(n_bodies);
        for (h, _) in self.bodies.iter() {
            self.arena_idx_map.push(h);
        }
        self.arena_idx_map_body_count = n_bodies;
        let idx = &self.arena_idx_map;

        for (cmd_type, body_index, a0, a1, a2) in commands {
            // 命令环是跨进程写入的不可信输入：payload 一律做有限性校验，按命令
            // 实际消费的字段判定（0..=8 消费 a0..a2；9..=11 只消费 a0；
            // WakeUp/Sleep(5/6) 不消费 payload，未知类型本就忽略）。非有限的力 /
            // 速度 / 位姿 / 阻尼一旦注入（add_force / set_linvel / set_position / …）
            // 会把 NaN/Inf 永久写进积分态且无法恢复，故整条命令丢弃。命令环 header
            // 没有「丢弃计数」字段（布局冻结），与未知命令类型一样静默丢弃。
            let args_finite = match cmd_type {
                0..=8 => a0.is_finite() && a1.is_finite() && a2.is_finite(),
                9..=11 => a0.is_finite(),
                _ => true,
            };
            if !args_finite {
                continue;
            }
            let h = match idx.get(body_index as usize) {
                Some(&h) => h,
                None => continue,
            };
            let body = match self.bodies.get_mut(h) {
                Some(b) => b,
                None => continue,
            };
            match cmd_type {
                // AddForce — RapierForce 路径直接 add_force；显式积子路径先攒到
                // `arena_cmd_forces`，由 `explicit_substep` 折成附加加速度注入
                // （rapier 的 user_force 在显式路径下不参与积分）。
                0 => {
                    // Keyed by the rapier slot id, which is what the reader in
                    // `explicit_substep` uses (`handle.into_raw_parts().0`).
                    // Keying this by the *arena* index made write and read
                    // disagree as soon as any body had been removed: the
                    // accumulated force then landed on a different body or was
                    // dropped via `get(...) == None`.
                    //
                    // Cached in BOTH paths now: the explicit integrators fold it
                    // into an extra acceleration (`explicit_substep`), and the
                    // RapierForce path re-applies it after every substep's
                    // `reset_forces` — otherwise a force written through the
                    // command ring only survived the first substep (the ring is
                    // drained once, later substeps reset it away) and was
                    // silently truncated to 1/N of the intended impulse under
                    // MC time compression (`cosmosWorldStep(dt > 10s)`).
                    let key = h.into_raw_parts().0 as usize;
                    if key >= self.arena_cmd_forces.len() {
                        self.arena_cmd_forces.resize_with(key + 1, || None);
                    }
                    let existing = self.arena_cmd_forces[key].unwrap_or(Vector::ZERO);
                    self.arena_cmd_forces[key] = Some(existing + Vector::new(a0, a1, a2));
                }
                // AddTorque — cached for the RapierForce path (same substep
                // truncation problem as AddForce); re-applied per substep in
                // `step_via_rapier_force`. The explicit path ignores torques
                // (it does not integrate angular motion), so it stays unused
                // there.
                1 => {
                    let key = h.into_raw_parts().0 as usize;
                    if key >= self.arena_cmd_torques.len() {
                        self.arena_cmd_torques.resize_with(key + 1, || None);
                    }
                    let existing = self.arena_cmd_torques[key].unwrap_or(Vector::ZERO);
                    self.arena_cmd_torques[key] = Some(existing + Vector::new(a0, a1, a2));
                }
                // SetVelocity
                2 => {
                    body.set_linvel(Vector::new(a0, a1, a2), true);
                }
                // ApplyImpulse
                3 => {
                    body.apply_impulse(Vector::new(a0, a1, a2), true);
                }
                // ApplyTorqueImpulse
                4 => {
                    body.apply_torque_impulse(Vector::new(a0, a1, a2), true);
                }
                // WakeUp
                5 => {
                    body.wake_up(true);
                }
                // Sleep
                6 => {
                    body.sleep();
                }
                // SetRotation — a0..a2 = axis·angle vector (magnitude = angle rad)
                7 => {
                    let axis_angle = Vector::new(a0, a1, a2);
                    let angle = axis_angle.length();
                    if angle > 1e-12 {
                        let unit_axis = axis_angle / angle;
                        body.set_rotation(Rotation::from_axis_angle(unit_axis, angle), true);
                    }
                }
                // SetPose — a0..a2 = position, rotation kept
                8 => {
                    let pos = rapier3d::prelude::Pose::from_parts(
                        Vector::new(a0, a1, a2),
                        *body.rotation(),
                    );
                    body.set_position(pos, true);
                }
                // SetGravityScale — a0 = scale
                9 => {
                    body.set_gravity_scale(a0, true);
                }
                // SetLinearDamping — a0 = damping
                10 => {
                    body.set_linear_damping(a0);
                }
                // SetAngularDamping — a0 = damping
                11 => {
                    body.set_angular_damping(a0);
                }
                // Unknown command type — ignore (defensive; Java only writes known types).
                _ => {}
            }
        }
    }

    /// 设/改 n-body 中心天体（用于环境扰动力：大气密度/太阳方向参考）。
    /// 传 `None` 清除，则后续不施加基于中心天体的大气阻力。
    pub fn set_central_body(
        &mut self,
        body: Option<&'static mps_formula::celestial_data::CelestialBody>,
    ) {
        self.central_body = body;
    }

    /// 注册一个天体引力源。返回其索引便于后续移除/启用切换。
    /// 某个天体引力源在**根帧**里的质心位置。
    ///
    /// [`crate::gravity::CelestialSource::position`] 的口径随 `frame` 变化（见该字段
    /// 文档），所以「根帧坐标」必须按帧图换算，不能直接读字段。这里给出唯一正确的
    /// 入口。
    ///
    /// `None` = 下标越界，或源的帧在帧图里不存在/不可达（那时没有正确的根帧坐标）。
    pub fn celestial_root_position(&self, index: usize) -> Option<Vector> {
        let src = self.celestials.get(index)?;
        match src.frame {
            None => Some(src.position),
            Some(f) => {
                let origin = self.frames.graph().origin_in_root(f).ok()?;
                Some(origin.to_vector() + src.position)
            }
        }
    }
    pub fn add_celestial(&mut self, source: CelestialSource) -> usize {
        self.celestials.push(source);
        self.celestials.len() - 1
    }

    /// 注册一个自然卫星（月球）引力源，复用 [`Self::add_celestial`] 的球谐
    /// 基础设施。卫星以 `Moon` 点质量载入：`max_degree=0`、球谐系数为空、
    /// `j2..j6=0`、无大气/太阳光压（月球级小天体无需高阶场）。返回索引。
    pub fn add_moon(&mut self, moon: &'static Moon) -> usize {
        let body = CelestialBody {
            name: moon.name,
            gm: moon.gm,
            equatorial_radius: moon.radius,
            flattening: 0.0,
            rotation_rate: 0.0,
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            j5: 0.0,
            j6: 0.0,
            max_degree: 0,
            c_coeffs: &[],
            s_coeffs: &[],
            ref_radius: moon.radius,
            surface_density: 0.0,
            scale_height: 0.0,
            solar_pressure_constant: 0.0,
        };
        self.add_celestial(CelestialSource::new(Box::leak(Box::new(body)), 0))
    }

    /// 按 `MOONS` 数组下标注册卫星。越界返回 `None`（供 FFI 转 -1 守卫）。
    pub fn add_moon_by_index(&mut self, index: i32) -> Option<usize> {
        let i = usize::try_from(index).ok()?;
        let moon = MOONS.get(i)?;
        Some(self.add_moon(moon))
    }

    /// 注册一个 n-body 互引力质点源（给定质量 kg），作为**纯点质量**（monopole）。
    /// 远场/近场均按 `a = G·M·r̂ / r²` 算，与历史行为完全一致。若刚体已插入，
    /// 也可直接调 [`Self::insert_body_as_gravity_source`]。
    ///
    /// `mass` 必须**有限且为正**：`NaN` / `±Inf` / 非正质量会得到非法 `gm`，
    /// 进而把非有限加速度注入 n-body 互引力、污染整条积分链。非法质量被
    /// **静默拒绝**（本方法不写线程局部错误槽；FFI 边界 `ffi::cosmos_world_add_n_body`
    /// 负责 `set_error(ERR_INVALID_ARGUMENT)` 并返回 0）。
    ///
    /// 不规则分布（非球星体、土豆星、双瓣小行星）请用 [`Self::add_n_body_irregular`]
    /// ——它带一组离散质量点来表达延展/非对流球对称的质量分布。
    pub fn add_n_body(&mut self, handle: RigidBodyHandle, mass: f64) {
        if !mass.is_finite() || mass <= 0.0 {
            return;
        }
        let gm = gm_from_mass(mass);
        self.n_body_sources.push(NBodySource::monopole(handle, gm));
    }

    /// 注册一个**不规则质量分布**的 n-body 互引力源：
    /// - `total_mass`：源总质量（kg），用于远场 monopole 快路径与刚体质量变化时的
    ///   `gm` 比例刷新（见 `refresh_n_body_sources`）。
    /// - `points`：本体局部坐标下的离散质量点（每个点带 `gm=G·mᵢ` 与 `local_offset`）。
    ///   各 `gm` 之和理想上等于 `G·total_mass`（守恒），但代码不强求——近场走 Σ 自洽、
    ///   远场走 `gm` 自洽，两者仅在 `bounding_radius=0` 或空 `points` 时才会被一起用到。
    /// - `bounding_radius`：这些 `points` 的边界球半径（世界米）。距源质心
    ///   ≤ `NEAR_FIELD_FACTOR · bounding_radius` 时走质点求和，更远则切回 monopole。
    ///
    /// 当刚体质量随后变化（燃料燃烧等变质量场景），`refresh_n_body_sources` 会按
    /// `新body.mass / 注册 total_mass` 比例同步缩放每点的 `gm`（和总 `gm`），让源
    /// 互引力大小随当前质量走、方向结构仍由 `points / local_offset` 决定。
    pub fn add_n_body_irregular(
        &mut self,
        handle: RigidBodyHandle,
        total_mass: f64,
        points: Vec<crate::gravity::MassPoint>,
        bounding_radius: f64,
    ) {
        let total_gm = gm_from_mass(total_mass);
        self.n_body_sources.push(NBodySource::irregular(
            handle,
            total_gm,
            points,
            bounding_radius,
        ));
    }

    /// 设置某刚体的环境扰动配置。
    ///
    /// 句柄须指向本世界**已存在**的刚体（与本文件其余 API 一致）；无效句柄
    /// （伪造 / 已移除）直接返回、不做任何修改——此前实现会按未校验的槽 id
    /// `resize(idx + 1)` 扩容 `perturbations`，伪造 u64（槽 id ~2³²）可触发
    /// 数百 GB 的分配（P1）。
    pub fn set_perturbation(&mut self, handle: RigidBodyHandle, cfg: PerturbationConfig) {
        if self.bodies.get(handle).is_none() {
            return;
        }
        let idx = handle.into_raw_parts().0 as usize;
        if idx >= self.perturbations.len() {
            self.perturbations.resize(idx + 1, None);
        }
        self.perturbations[idx] = Some(cfg);
    }

    /// 插入一个已配置好的刚体 builder，返回其句柄。
    pub fn insert_body(&mut self, builder: RigidBodyBuilder) -> RigidBodyHandle {
        let mut rb = builder.build();
        // Rapier builder 只把 additional_mass_properties 暂存到
        // `additional_local_mprops`，要等 pipeline.step 里的
        // `handle_user_changes_to_rigid_bodies` 才会并入 `local_mprops` 并据
        // 此计算 effective_inv_mass。在 step 之前调用方若立即需要 mass/受力
        // 大小正确，就显式重算一次。
        rb.recompute_mass_properties_from_colliders(&self.colliders);
        self.bodies.insert(rb)
    }

    /// 插入刚体并将其质量登记为 n-body 源（一步到位）。
    pub fn insert_body_as_gravity_source(
        &mut self,
        builder: RigidBodyBuilder,
        mass: f64,
    ) -> RigidBodyHandle {
        let handle = self.insert_body(builder);
        self.add_n_body(handle, mass);
        handle
    }

    /// 取刚体当前位置。
    pub fn body_translation(&self, handle: RigidBodyHandle) -> Option<Vector> {
        self.bodies.get(handle).map(|b| b.translation())
    }

    /// 取刚体线速度。
    pub fn body_linvel(&self, handle: RigidBodyHandle) -> Option<Vector> {
        self.bodies.get(handle).map(|b| b.linvel())
    }

    /// 取刚体质量。
    pub fn body_mass(&self, handle: RigidBodyHandle) -> Option<f64> {
        self.bodies.get(handle).map(|b| b.mass())
    }

    /// 设刚体总质量（`total_to_add` 是要设成的目标质量 kg）。返回设之前的旧
    /// 质量（`body.mass()`），便于测试/上层做比例。仅对存在的刚体有效；不存在
    /// 刚体返回 `None`。
    ///
    /// 实现走 rapier 的 `set_additional_mass`，让质量分布按均匀块近似更新；n-body
    /// 源 `gm` 的跟随刷新在 [`step`] / Verlet 子步开头的 `refresh_n_body_sources` 处
    /// 按 `body.mass()` 重算，调用本方法后下一帧自动反映新质量。
    pub fn set_body_mass(&mut self, handle: RigidBodyHandle, total_to_add: f64) -> Option<f64> {
        let b = self.bodies.get_mut(handle)?;
        let old = b.mass();
        // rapier 0.35：额外质量通过 set_additional_mass 重设；但 `body.mass()` 读
        // 的是 `local_mprops`（由碰撞体合成），`additional_local_mprops` 默认只在
        // 下一次 step 时才合成进去。这里随即调一次 recompute 让 `body.mass()`
        // 立即反映（无 collider 的刚体也走这条路径：recompute 把 additional
        // 并进 local，使后续读取与 step 路径一致）。nobody 异常路径无 collider
        // 时 recompute 只会把 additional 平移到 local，不引入额外误差。
        b.set_additional_mass(total_to_add, true);
        b.recompute_mass_properties_from_colliders(&self.colliders);
        Some(old)
    }

    /// 对本世界中的刚体计算"中心天体对其的洛希极限"报告。洛希极限 = 行星
    /// 表面对卫星潮汐力等于卫星自引力的距离；卫星在此距离内会被撕碎。
    ///
    /// 主星数据完全由 [`set_central_body`] 注册过的中心天体推导：`equatorial_radius`
    /// 取作主星半径；`GM`/`G`/`((4/3)·π·R³)` 反算出主星平均密度。卫星密度因
    /// `RigidBody` 自身不含此信息，**必须由调用方提供**（`secondary_density`，
    /// kg/m³，由您对刚体几何/物质模型的认知决定）。
    ///
    /// 轨道距离取刚体当前位置到中心天体质心（首个启用且 body 指针匹配的
    /// `CelestialSource` 的 `position`，默认世界原点）的模长 —— 与
    /// `celestial_acceleration` 的相对位矢约定一致（浮动原点重定心后随源
    /// `position` 平移）。
    ///
    /// 返回 `None` 当：
    /// - 未设 `central_body`，或其 `equatorial_radius`/`gm` 非正/退化；
    /// - 刚体不存在；
    /// - `secondary_density` 非有限正数。
    ///
    /// **不改推进** —— 仅做查询。期盼在越过极限时施加潮汐拉扯的物理效应，
    /// 应另行加力律；该函数为上层提供"距离是否已越界"的决策依据。
    pub fn roche_limit_for(
        &self,
        handle: RigidBodyHandle,
        secondary_density: f64,
    ) -> Option<RocheLimitReport> {
        let central = self.central_body?;
        let body = self.bodies.get(handle)?;
        let primary_radius = central.equatorial_radius;
        if primary_radius <= 0.0 || central.gm <= 0.0 {
            return None;
        }
        if !secondary_density.is_finite() || secondary_density <= 0.0 {
            return None;
        }
        // 主星平均密度 ρ = M / V = (GM/G) / ((4/3)·π·R³)
        let primary_mass = central.gm / G;
        let primary_density =
            primary_mass / ((4.0 / 3.0) * std::f64::consts::PI * primary_radius.powi(3));
        // 到中心天体质心的距离：取匹配的天体源位置（重定心后不再是原点）；
        // 没有匹配源时回退历史行为（到世界原点的模长）。
        let orbital_distance = self
            .celestials
            .iter()
            .find(|s| s.enabled && std::ptr::eq(s.body, central))
            .map(|s| (body.translation() - s.position).length())
            .unwrap_or_else(|| body.translation().length());
        roche_limit_report(
            primary_radius,
            primary_density,
            secondary_density,
            orbital_distance,
        )
    }

    /// 计算围绕该刚体的 Hill 球半径——其引力主导区域，是与 `roche_limit_for`
    /// 互补的另一判据：Roche 极限告知"卫星被主星潮汐撕碎"的距离，
    /// Hill 球告知"主星之外的引力主导范围"（适合判断小卫星/航天器能否稳定
    /// 围绕该刚体运行而不被主星剥离）。
    ///
    /// `r_H ≈ a · (1 - e) · (m_sec / (3·m_pri))^(1/3)`。
    ///
    /// 主星质量 m_pri 由 `set_central_body` 注册的天体 `GM/G` 反算；卫星质量
    /// m_sec 取自刚体本身；半长轴 a 与离心率 e 由调用方提供——CosmosWorld
    /// 直推轨道，不维护开普勒根数，故需用户态（如基于 `body_state` 通过
    /// `mps_formula::spaceflight::state_to_elements` 反算后传入）。
    ///
    /// 返回 `None` 当未设 `central_body` / 刚体不存在 / `a` 或 `e` 非法 /
    /// `gm`≤0 / 刚体质量≤0。
    pub fn hill_radius_for(
        &self,
        handle: RigidBodyHandle,
        semi_major_axis: f64,
        eccentricity: f64,
    ) -> Option<f64> {
        let central = self.central_body?;
        let body = self.bodies.get(handle)?;
        let body_mass = body.mass();
        if central.gm <= 0.0 || body_mass <= 0.0 {
            return None;
        }
        let primary_mass = central.gm / G;
        hill_sphere_radius(primary_mass, body_mass, semi_major_axis, eccentricity)
    }

    /// 取刚体完整状态切片（用于轨道诊断）。
    pub fn body_state(&self, handle: RigidBodyHandle) -> Option<BodyState> {
        self.bodies
            .get(handle)
            .map(|b| BodyState::new(b.translation(), b.linvel()))
    }

    /// 当前动态刚体数量。
    pub fn dynamic_body_count(&self) -> usize {
        self.bodies.iter().filter(|(_, b)| b.is_dynamic()).count()
    }

    /// 推进一个步长。
    ///
    /// 按 `orbit_integration` 配置选路径：
    /// - `RapierForce`：把合力用 `add_force` 注入，rapier 内部 semi-implicit Euler。
    ///   `dt > MAX_STEP_DT` 时内部自动拆成若干 ≤`MAX_STEP_DT` 的子步，每子步
    ///   重注入力，返回 [`StepResult::Substepped`]。
    /// - 其它模式（`Verlet` / `Yoshida4` / `ForestRuth8` / `*Kahan`）：天体引力 +
    ///   n-body 由 [`crate::integrator`] 显式辛积分写回 translation/linvel，rapier
    ///   只跑碰撞/约束/姿态。子步数由 `verlet_substeps` 控制（自适应模式下另由
    ///   近心点动态加密）。
    ///
    /// 返回 [`StepResult`]，调用方可据此判断"为什么没推进"。
    pub fn step(&mut self, dt: f64) -> StepResult {
        if !dt.is_finite() {
            return StepResult::Skipped(StepSkipReason::NonFinite);
        }
        if dt <= 0.0 {
            return StepResult::Skipped(StepSkipReason::NonPositive);
        }

        // --- Arena: drain Java commands (Java→Rust zero-copy channel) ---
        // 在物理推进之前把 Java 写入命令环的命令应用到刚体；推进结束后 flush
        // body 槽供 Java 零拷贝回读（见本方法尾部）。
        //
        // 注意：`RapierForce` 路径**不能**在这里 drain。`step_via_rapier_force`
        // 会先 `reset_forces` 再注入引力，任何在 reset 之前 `add_force` 进来的
        // arena 命令都会被清零，宿主看到的现象是「命令环里的力全部丢失，但
        // SetVelocity / ApplyImpulse 仍然生效」。RapierForce 的 drain 因此放在
        // `step_via_rapier_force` 内部、reset 之后（见该函数）。
        let result = match self.orbit_integration {
            OrbitIntegration::RapierForce => {
                // 命令环 drain 一次（攒进 arena_cmd_forces / arena_cmd_torques），
                // 随后每个子步在 reset 之后重新施加——见 `step_via_rapier_force`。
                // 不能在子步循环内 drain：ring 在第一子步就被清空，后续子步拿不到
                // 命令，而每子步的 `reset_forces` 会把上一子步的力清掉。
                self.drain_arena_commands();
                if dt > MAX_STEP_DT {
                    let substeps = (dt / MAX_STEP_DT).ceil() as u32;
                    let sub_dt = dt / substeps as f64;
                    for _ in 0..substeps {
                        self.step_via_rapier_force(sub_dt);
                    }
                    StepResult::Substepped { substeps, sub_dt }
                } else {
                    self.step_via_rapier_force(dt);
                    StepResult::Stepped(dt)
                }
            }
            OrbitIntegration::Verlet
            | OrbitIntegration::Yoshida4
            | OrbitIntegration::ForestRuth8
            | OrbitIntegration::Yoshida4Kahan
            | OrbitIntegration::ForestRuth8Kahan => {
                // 显式积子路径把 arena 的 AddForce 攒进 `arena_cmd_forces`，
                // 由 `explicit_substep` 折成附加加速度，所以必须先 drain。
                self.drain_arena_commands();
                self.step_via_explicit(dt);
                StepResult::Stepped(dt)
            }
        };

        // 宇宙时间戳只**在真的推进时**前进：`Skipped` 分支（非有限/非正 dt）
        // 没有让任何体动，时间也不该走——否则「跳过一步」会凭空消耗时间。
        //
        // **但 `Substepped` 必须推进**：它走了整整 `dt` 秒（只是内部分成若干子步），
        // 时间轴得跟着走。早期版本只认 `Stepped`，于是「每步 > MAX_STEP_DT」的
        // RapierForce 世界里时钟永远不动 → 存档记旧时刻 → 域缺口算小 → 补算不足，
        // 而且没有任何错误。
        if matches!(
            result,
            StepResult::Stepped(_) | StepResult::Substepped { .. }
        ) {
            self.timestamp_micros = self
                .timestamp_micros
                .saturating_add(micros_from_seconds(dt));
        }

        // --- Arena: flush body slots (Rust→Java zero-copy readback) ---
        if let Some(ref arena) = self.shared_arena {
            // 每个体附带**所属区块**（星域 ADR-0055 + 宇宙域 ADR-0056）：宿主按
            // 区块加载/卸载要的是「这块空间」，所以取的是最近的**祖先**，不是体
            // 自己的帧。两级一次走完父链。
            let frames = &self.frames;
            let domains = &self.domains;
            arena.flush_all_bodies_with_chunks(&self.bodies, &|handle| {
                Self::enclosing_chunk(frames, domains, handle)
            });
        }

        // 每条 step 尾部清空本步攒下的命令合力/合力矩（命令环 SPSC，单次 drain
        // 的累积只服务本步；显式路径用 `arena_cmd_forces`，RapierForce 路径两个
        // 都用），避免泄漏到下步。
        self.arena_cmd_forces.clear();
        self.arena_cmd_torques.clear();

        result
    }

    /// 无线电传播：收集反射天体最新位置 → 推进一轮。
    /// 由 Java 在天体 step 之后显式调用（节点/信号已提交）。
    pub fn radio_step(&mut self) {
        let Some(radio) = self.radio.as_mut() else {
            return;
        };

        // 先取出反射体句柄/半径，避免与下方 radio.step(&mut self) 借用冲突
        let reflector_desc: Vec<(RigidBodyHandle, f64)> = radio
            .reflectors()
            .iter()
            .map(|r| (r.handle, r.radius))
            .collect();

        let now_ms = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0);

        // 反射天体位置：直接读本世界刚体（f64，无 Java 拷贝）
        let mut reflector_pos: Vec<crate::radio::ReflectorState> =
            Vec::with_capacity(reflector_desc.len());
        for (handle, radius) in reflector_desc {
            if let Some(pos) = self.bodies.get(handle).map(|b| b.translation()) {
                let (idx, generation) = handle.into_raw_parts();
                reflector_pos.push(crate::radio::ReflectorState {
                    handle_raw: ((idx as u64) << 32) | (generation as u64),
                    pos,
                    radius,
                });
            }
        }
        radio.step(&reflector_pos, now_ms);
    }

    // ==================== Radio 子世界操作 ====================

    /// 启用无线电传播子世界（幂等；已启用则 no-op）。
    pub fn enable_radio(&mut self) {
        if self.radio.is_none() {
            self.radio = Some(crate::radio::RadioWorld::new());
        }
    }

    /// 是否已启用无线电。
    pub fn radio_enabled(&self) -> bool {
        self.radio.is_some()
    }

    /// 设置无线电波速（m/s）。Java 建完世界调一次；没启用 radio 时忽略。
    pub fn radio_set_wave_speed(&mut self, speed: f64) {
        if let Some(radio) = self.radio.as_mut() {
            radio.set_wave_speed(speed);
        }
    }

    /// 当前波速（m/s）；没启用 radio 返回 0。
    pub fn radio_wave_speed(&self) -> f64 {
        self.radio.as_ref().map_or(0.0, |radio| radio.wave_speed())
    }

    /// 注册一个反射天体（行星/恒星等，按刚体句柄 + 半径）。
    /// 返回 false 表示尚未启用 radio 或句柄无效。
    pub fn radio_add_reflector(&mut self, handle: RigidBodyHandle, radius: f64) -> bool {
        let Some(radio) = self.radio.as_mut() else {
            return false;
        };
        if self.bodies.get(handle).is_none() {
            return false;
        }
        radio.add_reflector(handle, radius);
        true
    }

    /// 移除反射天体。
    pub fn radio_remove_reflector(&mut self, handle: RigidBodyHandle) {
        if let Some(radio) = self.radio.as_mut() {
            radio.remove_reflector(handle);
        }
    }

    /// 提交一个无线电收发器（注册或按 id 覆盖）。
    pub fn radio_register_node(&mut self, node: crate::radio::RadioNode) {
        if let Some(radio) = self.radio.as_mut() {
            radio.register_node(node);
        }
    }

    /// 整表覆盖提交收发器（Java 每 tick 传全量在线节点）。
    pub fn radio_set_nodes(&mut self, nodes: Vec<crate::radio::RadioNode>) {
        if let Some(radio) = self.radio.as_mut() {
            radio.set_nodes(nodes);
        }
    }

    /// 注销收发器。
    pub fn radio_unregister_node(&mut self, id: u64) {
        if let Some(radio) = self.radio.as_mut() {
            radio.unregister_node(id);
        }
    }

    /// 提交一个信号（发射）。
    pub fn radio_submit_signal(&mut self, signal: crate::radio::ActiveSignal) {
        if let Some(radio) = self.radio.as_mut() {
            radio.submit_signal(signal);
        }
    }

    /// 批量提交信号（发射列表）。
    pub fn radio_submit_signals(&mut self, signals: Vec<crate::radio::ActiveSignal>) {
        if let Some(radio) = self.radio.as_mut() {
            for signal in signals {
                radio.submit_signal(signal);
            }
        }
    }

    /// 取走本轮传播结果（信号 id、接收节点 id、功率、频移）。
    pub fn radio_take_results(&mut self) -> Vec<crate::radio::RadioResult> {
        self.radio
            .as_mut()
            .map(|r| r.take_results())
            .unwrap_or_default()
    }

    pub fn radio_node_count(&self) -> usize {
        self.radio.as_ref().map_or(0, |r| r.node_count())
    }

    pub fn radio_reflector_count(&self) -> usize {
        self.radio.as_ref().map_or(0, |r| r.reflector_count())
    }

    /// 批量推进 `n` 个步长，每步 `dt` 秒。等价于循环 `step(dt)`，但把 `dt`
    /// 合法性校验前置一次。返回累计诊断：
    /// - `Ok(())`：所有步都正常推进。
    /// - `Err(reason)`：`dt` 非法，整批未推进。
    pub fn step_n(&mut self, dt: f64, n: u32) -> Result<(), StepSkipReason> {
        if !dt.is_finite() {
            return Err(StepSkipReason::NonFinite);
        }
        if dt <= 0.0 {
            return Err(StepSkipReason::NonPositive);
        }
        for _ in 0..n {
            // step 内部对合法 dt 不会再返回 Skipped，这里丢弃每步的 StepResult。
            let _ = self.step(dt);
        }
        Ok(())
    }

    /// 取所有 n-body 源（只读）。
    pub fn n_body_sources(&self) -> &[NBodySource] {
        &self.n_body_sources
    }

    // ==================== 帧作用域（ADR-0050） ====================

    /// 帧作用域（只读）：参考系图 + 每体的权威帧内状态。
    pub fn frames(&self) -> &FrameScope {
        &self.frames
    }

    /// 帧作用域（可变）：加帧、划转体、改帧原点。
    ///
    /// 直接改帧内状态会绕过积分器的缓存视图同步——**改完必须调
    /// [`Self::sync_framed_root_views`]**，否则 `translation`（arena/查询/宿主
    /// 读的那个）会停在旧值。本方法留给测试与宿主建场景用；稳态演进走 `step`。
    pub fn frames_mut(&mut self) -> &mut FrameScope {
        &mut self.frames
    }

    /// 把刚体登记到 `frame` 下，用它的**当前根帧坐标**作起点（体不跳位）。
    ///
    /// 根帧坐标存不下帧内坐标时（`1e26 m` 处离帧原点 `7e6 m`——该量级 ulp 是
    /// `2.2e10 m`）必须改用 [`Self::assign_frame_local`]：本入口从根帧反推，
    /// 那种情形下会得到 0。见 [`FrameScope::assign`]。
    ///
    /// 拒绝情形（都会静默算错，所以显式失败）：
    /// - 非 `Verlet`/`Yoshida4`/`ForestRuth8` 模式：`RapierForce` 的积分发生在
    ///   `translation`（根帧），`*Kahan` 的累加态按根帧槽号存，两者都没有帧内
    ///   精度的位置；
    /// - 帧带非恒等姿态：缺科氏/离心项；
    /// - 帧不存在 / 根帧坐标非有限 / 句柄不存在。
    pub fn assign_frame(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        let Some(b) = self.bodies.get(handle) else {
            return Err(FrameError::UnknownFrame);
        };
        let (pos, vel) = (b.translation(), b.linvel());
        self.frames.assign(handle, frame, pos, vel)?;
        // 碰撞分组：跨帧不做接触（见 `FrameScope::collision_groups_for`）。
        // cosmos 当前不创建 collider，这里遍历的是空集——钩子先就位。
        self.apply_frame_collision_groups();
        Ok(())
    }

    /// 把刚体登记到 `frame` 下，**直接给帧内坐标**（多尺度场景的正确入口）。
    ///
    /// 与 [`Self::assign_frame`] 的差别只有坐标来源：这里不从根帧反推，因此
    /// 不怕根帧坐标已经丢掉有效位。拒绝情形相同。
    pub fn assign_frame_local(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        let Some(b) = self.bodies.get(handle) else {
            return Err(FrameError::UnknownFrame);
        };
        let vel = b.linvel();
        self.frames.assign_local(handle, frame, local, vel)?;
        self.apply_frame_collision_groups();
        // 立刻同步缓存视图，让 arena / 查询读到正确的根帧坐标。
        self.sync_framed_root_views();
        Ok(())
    }

    /// 回放专用：登记带帧体并**直接用录制的帧内速度**（不读 `b.linvel()`）。
    ///
    /// [`Self::assign_frame_local`] 从刚体读速度——那是根帧缓存视图，在转动帧里
    /// 与帧内速度差 `ω×r`。回放必须用录制值，否则每恢复一次就注入一次错误。
    pub fn replay_attach(
        &mut self,
        handle: RigidBodyHandle,
        frame: FrameId,
        local: Position,
        velocity: Vector,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        if self.bodies.get(handle).is_none() {
            return Err(FrameError::UnknownFrame);
        }
        self.frames.assign_local(handle, frame, local, velocity)?;
        self.apply_frame_collision_groups();
        self.sync_framed_root_views();
        Ok(())
    }

    /// **跨帧重挂**一个带帧体（彗星捕获 / 逃逸，[ADR-0054]）。
    ///
    /// 语料：彗星在恒星系里走周期轨道，进入行星希尔球后被**捕获**——它从此属于
    /// 行星系，权威坐标变成「相对行星的坐标」。这不是把位置搬一下那么简单：
    ///
    /// 1. 坐标要经**最近公共祖先**换算（恒星系与行星系的公共祖先是恒星，不是
    ///    根——绕根会在 `1e26` 上丢掉整个 `1.5e11 m` 的间距）；
    /// 2. 速度要换基（转动帧的牵连速度 `ω×r` 两边不同）；
    /// 3. `translation` 缓存视图要立刻重建，否则宿主读到的还是旧帧的投影。
    ///
    /// 逃逸是反向调用（行星帧 → 恒星帧），同一个入口。
    ///
    /// 返回 `Err` 且**不改任何状态**：体不存在、帧不存在、不同根、嵌套转动。
    /// 捕获失败比捕获到错的位置好——错的位置会让整条后续轨迹静默偏掉。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    pub fn reparent_frame(
        &mut self,
        handle: RigidBodyHandle,
        new_frame: FrameId,
    ) -> Result<(), FrameError> {
        self.check_frame_integration_mode()?;
        // 先在 `FrameScope` 里做完整换算（失败时它自己不改状态）。
        self.frames.reparent(handle, new_frame)?;
        // 换基后帧变了，碰撞分组要跟着走（每帧一组）。
        self.apply_frame_collision_groups();
        // 立刻重建根帧缓存视图：宿主/arena 读的是它。
        self.sync_framed_root_views();
        Ok(())
    }

    /// 把天体源降到 `probe_frame` 的坐标系（**最近公共祖先**口径，[ADR-0054]）。
    ///
    /// 每一项是「该源在探针帧里的坐标」：
    ///
    /// - 源声明了 `frame` 时走 [`FrameGraph::position_in`]（NCA，路径最短）；
    /// - 源未声明帧时按根帧处理：`src.position − 帧原点`（老路径）。
    ///
    /// 绕根是错的：`1e26` 处 ulp 是 `1.6e10 m`，星-行星 `1.5e11 m` 的间距在那个
    /// 量级上只剩一位有效数字，引力方向会算歪。NCA 让每一步减法都在**本级尺度**
    /// 上发生。
    ///
    /// 返回长度与 `self.celestials` 相同；某源算不出来（不同根）时**保留根帧
    /// 口径的退路**而不是丢弃该项——丢弃会让它静默不产生引力，比算偏更难查。
    ///
    /// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
    fn localize_celestials_for(&self, probe_frame: FrameId) -> Vec<Vector> {
        let graph = self.frames.graph();
        let frame_origin = graph
            .origin_in_root(probe_frame)
            .map(|o| Offset::between(o, Position::ORIGIN))
            .unwrap_or(Offset::ZERO);
        self.celestials
            .iter()
            .map(|src| match src.frame {
                Some(sf) if sf != probe_frame => graph
                    .position_in(probe_frame, Position::from_vector(src.position), sf)
                    .map(|p| p.to_vector())
                    .unwrap_or_else(|_| {
                        (Position::from_vector(src.position) - frame_origin).to_vector()
                    }),
                Some(_) => src.position, // 同帧：坐标本来就是这一系的
                None => (Position::from_vector(src.position) - frame_origin).to_vector(),
            })
            .collect()
    }

    /// 为带帧探针准备一份**已定位**的源视图（[ADR-0054]）：
    /// 天体源 / n-body 源（位置表 + SOA 表）/ 太阳位置，全部降到 `probe_frame`。
    ///
    /// # 为什么 n-body 也要走这一步
    ///
    /// n-body 源的位置原先取自 `body.translation()`——那是**根帧缓存视图**。对
    /// 一级链没问题（[ADR-0050] §2 的结论），但五级链上它是沿链累加出来的，
    /// 自带 `1e11 m` 量级舍入：星-行星 `1.5e11 m` 的间距只剩一位有效数字，
    /// 互引力方向会算歪。
    ///
    /// 本方法按源**自己声明的帧**降到探针帧：
    ///
    /// | 源的情形 | 口径 |
    /// | --- | --- |
    /// | 源刚体带帧 | `position_in`（最近公共祖先，精确） |
    /// | 源刚体不带帧 | `position_from_root`（只能走根，源没有别的坐标可言） |
    ///
    /// 第二行是**已知的次优路径**，但它不是回归：不带帧的源本来就只有根帧坐标。
    /// 与之对应的规则写在 ADR-0054：要跨尺度 n-body，源就必须带帧。
    ///
    /// 姿态表（`scratch_source_rotations`）不参与定位——姿态是纯方向量，换基只
    /// 影响方向而不影响「哪个源」，且不规则质量分布近场用的是同一帧内的相对量。
    ///
    /// 一次性填四张表而不是分四次查图：查图是 `O(depth)` 的链式运算，逐表重算会
    /// 让每探针的成本翻几倍，而带帧体通常只有个位数。
    ///
    /// [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
    fn prepare_frame_view(&mut self, probe_frame: FrameId) {
        // 先算天体源与太阳（只读 `frames` + `celestials`）。
        self.scratch_celestial_local = self.localize_celestials_for(probe_frame);

        let graph = self.frames.graph();
        let frame_origin = graph
            .origin_in_root(probe_frame)
            .map(|o| Offset::between(o, Position::ORIGIN))
            .unwrap_or(Offset::ZERO);

        // 太阳（光压扰动）：同样降到探针帧。未设太阳时保持原值（零），
        // `add_perturbation_segment` 在没有 `enable_solar` 时不读它。
        self.scratch_sun_local = if self.sun_position == Vector::ZERO {
            Vector::ZERO
        } else {
            graph
                .position_from_root(probe_frame, Position::from_vector(self.sun_position))
                .map(|p| p.to_vector())
                .unwrap_or_else(|_| {
                    (Position::from_vector(self.sun_position) - frame_origin).to_vector()
                })
        };

        // n-body 源：按 arena slot 铺开的表 + `n_body_sources` 同序的 SOA 表。
        let buf_len = self.scratch_source_positions.len();
        self.scratch_source_positions_local.truncate(buf_len);
        if self.scratch_source_positions_local.len() < buf_len {
            self.scratch_source_positions_local
                .resize_with(buf_len, || Vector::ZERO);
        }
        self.scratch_source_pos_gm_local.clear();
        self.scratch_source_pos_gm_local
            .reserve(self.n_body_sources.len());

        for s in &self.n_body_sources {
            let idx = s.handle.into_raw_parts().0 as usize;
            // 源的权威位置：带帧时用帧内坐标，否则用根帧缓存视图。
            let localized = match self.frames.state(s.handle) {
                Some(st) if st.frame != probe_frame => graph
                    .position_in(probe_frame, st.position, st.frame)
                    .map(|p| p.to_vector())
                    .unwrap_or_else(|_| (st.position - frame_origin).to_vector()),
                Some(st) => st.position.to_vector(),
                None => graph
                    .position_from_root(
                        probe_frame,
                        Position::from_vector(self.scratch_source_positions[idx]),
                    )
                    .map(|p| p.to_vector())
                    .unwrap_or_else(|_| {
                        (Position::from_vector(self.scratch_source_positions[idx]) - frame_origin)
                            .to_vector()
                    }),
            };
            if idx < self.scratch_source_positions_local.len() {
                self.scratch_source_positions_local[idx] = localized;
            }
            self.scratch_source_pos_gm_local.push((localized, s.gm));
        }
    }

    /// 一个带帧刚体**所属的星域区块**（最近的星域祖先 + 边长指数）。
    ///
    /// 星域是区块（[ADR-0055]）：一块空间的所有实体共用同一个格点索引。一个体可能住在
    /// 行星帧里（比星域深得多），所以这里沿父链向上找**最近的**星域帧——那才是它所在的
    /// 那块空间。不在任何星域链上（或体不带帧）返回 `None`。
    ///
    /// 之所以不是「体自己的帧」：宿主按区块加载/卸载、按区块做 LOD 时，需要的是「这个
    /// 体属于哪一块」，而它的坐标系可能远比区块深。两者混用会让「区块」这个概念失去
    /// 意义。
    ///
    /// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
    pub fn enclosing_sector(
        frames: &crate::frame_scope::FrameScope,
        handle: RigidBodyHandle,
    ) -> Option<(crate::sector::SectorIndex, u32)> {
        let state = frames.state(handle)?;
        let graph = frames.graph();
        let mut cur = Some(state.frame);
        // 深度有硬上限（MAX_FRAME_DEPTH），循环必然终止。
        while let Some(id) = cur {
            let f = graph.frame(id)?;
            if let Some(s) = f.sector() {
                return Some(s);
            }
            cur = f.parent();
        }
        None
    }

    /// 登记一个**宇宙域**帧，让它进入加载/卸载管理（[ADR-0056]）。
    ///
    /// 建帧（`add_domain`）与登记分开是因为两者职责不同：帧图只管拓扑与坐标，
    /// 加载状态是**宿主侧的生命周期**，属于世界而不是帧图。分开也让「不关心域
    /// 生命周期的测试」不必碰注册表。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_register(&mut self, frame: FrameId) -> Result<(), FrameError> {
        let Some(f) = self.frames.graph().frame(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        let Some((index, edge_exp)) = f.domain() else {
            return Err(FrameError::UnknownFrame);
        };
        let (index, edge_exp) = (index.clone(), edge_exp);
        self.domains.register(frame, index, edge_exp);
        Ok(())
    }

    /// 该域是否已加载；`None` = 没登记过。
    pub fn domain_is_loaded(&self, frame: FrameId) -> Option<bool> {
        self.domains.is_loaded(frame)
    }

    /// 已加载 / 已卸载的域数。
    pub fn domain_loaded_count(&self) -> usize {
        self.domains.loaded_count()
    }
    /// 见 [`Self::domain_loaded_count`]。
    pub fn domain_unloaded_count(&self) -> usize {
        self.domains.unloaded_count()
    }

    /// 域注册表（只读）。
    pub fn domains(&self) -> &crate::domain_registry::DomainRegistry {
        &self.domains
    }

    /// 宇宙**时间戳**：仿真时间，单位**微秒**，由 [`Self::step`] 推进（[ADR-0057]）。
    ///
    /// 为什么是 `i64` 而不是 `f64`：`f64` 在 `t ≈ 1e12 s`（约 3 万年）处的 ulp 已经
    /// 有 `1.2e-4 s`，再往后连毫秒都不准。时间戳是**档案的一部分**，它丢掉精度，
    /// 「这个域落后了多少」就永远算不清。整数刻度不随绝对时刻损失分辨率。
    ///
    /// 它是整个世界**共同的时间轴**：所有已加载的域都在这个时刻上。域被归档时
    /// 记下当时的刻度，重载时据此算出缺口，见 [`Self::domain_restore_and_catch_up_from`]。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub fn timestamp(&self) -> i64 {
        self.timestamp_micros
    }

    /// 时间戳换算成秒（`f64`），**只**给物理计算用。
    ///
    /// 不要把结果存回时间戳：`f64` 秒在大时刻上会丢位数，而整数刻度不会。
    pub fn time_seconds(&self) -> f64 {
        seconds_from_micros(self.timestamp_micros)
    }

    /// 把时间轴设到某个刻度（离线续跑 / 读档后对齐历元）。
    ///
    /// 只改**时间标签**，不动任何体或帧的状态——「把时钟拨到 T」与「让世界演化到
    /// T」是两件事，后者见 [`Self::domain_restore_and_catch_up_from`]。
    ///
    /// 任何 `i64` 都是合法时刻（含负值：历元之前），所以没有拒绝分支。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub fn set_timestamp(&mut self, micros: i64) {
        self.timestamp_micros = micros;
    }

    /// 域子树里的所有帧（含域帧自己）。
    fn subtree_frames(&self, root: FrameId) -> Result<Vec<FrameId>, FrameError> {
        let graph = self.frames.graph();
        if graph.frame(root).is_none() {
            return Err(FrameError::UnknownFrame);
        }
        Ok(graph
            .ids()
            .filter(|id| graph.is_ancestor(root, *id))
            .collect())
    }

    /// **卸载**一个宇宙域：把权威状态存进缓存，并冻结域内的动态体（[ADR-0056]）。
    ///
    /// 为什么必须冻结：只拷状态不冻结的话，体在卸载期间继续积分，缓存立刻过期；
    /// 下次 `load` 会把它们拉回旧时刻——一次静默的「时间倒流」，比不缓存危险。
    ///
    /// 已是卸载态时返回 `Ok(())`（幂等）。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_unload(&mut self, frame: FrameId) -> Result<(), FrameError> {
        match self.domains.is_loaded(frame) {
            None => return Err(FrameError::UnknownFrame),
            Some(false) => return Ok(()),
            Some(true) => {}
        }
        let ids = self.subtree_frames(frame)?;

        // 1. 帧状态快照。
        let mut frames_snap = Vec::with_capacity(ids.len());
        for id in &ids {
            let Some(f) = self.frames.graph().frame(*id) else {
                return Err(FrameError::UnknownFrame);
            };
            frames_snap.push((*id, f.origin(), f.rotation(), f.angular_velocity()));
        }

        // 2. 域内带帧体的权威状态快照 + 体型。
        let mut bodies_snap = Vec::new();
        for h in self.frames.framed_handles().to_vec() {
            let Some(st) = self.frames.state(h) else {
                continue;
            };
            if !ids.contains(&st.frame) {
                continue;
            }
            let Some(body) = self.bodies.get(h) else {
                continue;
            };
            bodies_snap.push((h, st.position, st.velocity, body.angvel(), body.body_type()));
        }

        // 3. 冻结（改 Fixed）。必须在快照之后：快照要记的是**冻结前**的体型。
        //
        // **`KinematicPositionBased` 也必须冻**：它的位置由调用方的
        // `next_kinematic_position` 驱动，不冻的话「卸载」期间它照样被推进，而
        // `domain_load` 又把位置拉回卸载时刻——那就是静默的时间倒流（宿主的脚本
        // 说「它到这了」，世界说「不，它还在三小时前」，而且没有任何错误）。
        for (h, .., ty) in &bodies_snap {
            if matches!(
                ty,
                RigidBodyType::Dynamic
                    | RigidBodyType::KinematicVelocityBased
                    | RigidBodyType::KinematicPositionBased
            ) && let Some(b) = self.bodies.get_mut(*h)
            {
                b.set_body_type(RigidBodyType::Fixed, true);
            }
        }

        let Some(slot) = self.domains.slot_mut(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        slot.cache = Some(crate::domain_registry::DomainCache {
            frames: frames_snap,
            bodies: bodies_snap,
        });
        Ok(())
    }

    /// **加载**一个宇宙域：从缓存恢复帧状态与体内的权威状态，并还原体型（[ADR-0056]）。
    ///
    /// 已是加载态时返回 `Ok(())`（幂等）。
    ///
    /// 恢复写的是**帧内**坐标/速度（[ADR-0050] 的权威值），不是根帧视图——后者
    /// 只是缓存，深度一深就丢位。
    ///
    /// [ADR-0050]: ../../../docs/adr/0050-frame-scoped-bodies.md
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_load(&mut self, frame: FrameId) -> Result<(), FrameError> {
        let Some(slot) = self.domains.slot_mut(frame) else {
            return Err(FrameError::UnknownFrame);
        };
        let Some(cache) = slot.cache.take() else {
            return Ok(());
        };
        for (id, origin, rot, omega) in &cache.frames {
            let g = self.frames.graph_mut();
            g.set_origin(*id, *origin);
            g.set_rotation(*id, *rot);
            g.set_angular_velocity(*id, *omega);
        }
        for (h, pos, vel, angvel, ty) in &cache.bodies {
            self.frames.set_local_position(*h, *pos);
            self.frames.set_velocity(*h, *vel);
            if let Some(b) = self.bodies.get_mut(*h) {
                b.set_body_type(*ty, true);
                // 冻结清掉了速度（Rapier 的 `set_body_type(Fixed)` 把 `vels` 整体
                // 归零），这里必须补回角速度——不补的话一次 unload→load 之后自转
                // 永久为 0，而没有任何数值会报错。
                b.set_angvel(*angvel, true);
            }
        }
        Ok(())
    }

    /// **卸载并归档**一个宇宙域：先按 [`Self::domain_unload`] 冻结+缓存，再把缓存
    /// 写进 `store` 指定的目录（[ADR-0056] §7）。
    ///
    /// 已卸载的域也能归档（`domain_unload` 幂等），所以「卸载 → 归档」可以重复调，
    /// 不会因为「已经卸载了」而丢档。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_archive(
        &mut self,
        frame: FrameId,
        store: &crate::domain_store::DomainStore,
    ) -> Result<crate::domain_store::ArchiveStats, crate::domain_store::StoreError> {
        let archive = self.prepare_archive(frame)?;
        Ok(store.save(&archive)?)
    }

    /// **卸载并归档到指定的绝对文件路径**（[ADR-0056] §7）。
    ///
    /// 与 [`Self::domain_archive`] 相同，只是文件名由调用方定而不是由索引推出。
    /// 路径必须是**绝对**的：相对路径会随宿主的工作目录漂移，见
    /// [`crate::domain_store::DomainStore::ensure_absolute`]。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_archive_to(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::ArchiveStats, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        // 先校验路径再卸载：路径非法时不该把域弄成卸载态（那是「写失败但状态已变」
        // 的半途状态，比整体失败难恢复）。
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let archive = self.prepare_archive(frame)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        Ok(store.save_archive_to(path, &archive)?)
    }

    /// 取一份归档并**就地卸载**该域（`domain_archive` / `domain_archive_to` 共用）。
    ///
    /// 顺序是「先取档、后卸载」：卸载会把域内动态体冻成 `Fixed`，而归档要记的是
    /// **冻结前**的体型——否则恢复出来的物体全是 `Fixed`，永远不动。
    fn prepare_archive(
        &mut self,
        frame: FrameId,
    ) -> Result<crate::domain_store::DomainArchive, crate::domain_store::StoreError> {
        let archive = self.build_domain_archive(frame)?;
        self.domain_unload(frame)?;
        Ok(archive)
    }

    /// 把域子树抓成一份**自包含**归档（拓扑 + 层级 + 名字 + 状态 + 体）。
    ///
    /// 「自包含」的意思是：拿到这个结构，一个**空世界**也能把这棵子树重建出来
    /// （见 [`Self::apply_domain_archive`]）。所以它必须带父帧、层级与名字——这些
    /// 都不是坐标能推出来的。
    ///
    /// 帧按 id 升序（父帧一定先于子帧出现），这既让字节确定，也让重建只需一趟。
    pub fn build_domain_archive(
        &self,
        frame: FrameId,
    ) -> Result<crate::domain_store::DomainArchive, crate::domain_store::StoreError> {
        use crate::domain_store::{ArchivedBody, ArchivedFrame, DomainArchive, StoreError};
        let slot = self
            .domains
            .slot(frame)
            .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
        let (index, edge_exp) = (slot.index.clone(), slot.edge_exp);
        let ids = self.subtree_frames(frame)?;
        let in_subtree: std::collections::BTreeSet<FrameId> = ids.iter().copied().collect();

        let mut frames = Vec::with_capacity(ids.len());
        for id in &ids {
            let f = self
                .frames
                .graph()
                .frame(*id)
                .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
            frames.push(ArchivedFrame {
                id: *id,
                // 父帧不在子树里（域帧自己，或挂到别的树上的孤儿）就记 `None`。
                parent: f.parent().filter(|p| in_subtree.contains(p)),
                level: f.level(),
                name: f.name().map(str::to_owned),
                origin: f.origin(),
                rotation: f.rotation(),
                omega: f.angular_velocity(),
                sector: f.sector(),
            });
        }

        let mut bodies = Vec::new();
        for h in self.frames.framed_handles().to_vec() {
            let Some(st) = self.frames.state(h) else {
                continue;
            };
            if !in_subtree.contains(&st.frame) {
                continue;
            }
            let Some(b) = self.bodies.get(h) else {
                continue;
            };
            // **对已卸载的域再归档时，活体体型是 `Fixed`**（上一次卸载冻的它），
            // 那是一次冻结，不是定义。直接写进档会让「卸载 → 归档」第二次起把整个
            // 域的天体存成静止，恢复后永久不动，且不报错。
            //
            // 定义的真值在 `DomainCache`（它存的正是卸载**前**的体型）——
            // `build_world_archive` 已经按这条走了，这条路径以前没走。
            let cached_type = self
                .domains
                .slot(frame)
                .and_then(|s| s.cache.as_ref())
                .and_then(|c| {
                    c.bodies
                        .iter()
                        .find(|(cached, ..)| *cached == h)
                        .map(|(.., ty)| *ty)
                });
            bodies.push(ArchivedBody {
                handle: h,
                frame: st.frame,
                position: st.position,
                velocity: st.velocity,
                body_type: cached_type.unwrap_or_else(|| b.body_type()),
            });
        }

        let name = self
            .frames
            .graph()
            .frame(frame)
            .and_then(|f| f.name().map(str::to_owned));
        Ok(DomainArchive {
            frame,
            timestamp: self.timestamp_micros,
            index,
            edge_exp,
            name,
            frames,
            bodies,
        })
    }

    /// **从归档读回**一个宇宙域并恢复：读文件、校验、写回缓存，然后
    /// [`Self::domain_load`] 把状态装回仿真（[ADR-0056] §7）。
    ///
    /// 三道校验，缺一不可：
    ///
    /// 1. 归档里的帧号必须与请求的帧一致（防止把 A 域的档装到 B 域上）；
    /// 2. 归档引用的每个帧必须**还在帧图里**——归档只存状态不存拓扑；
    /// 3. 校验和由 [`crate::domain_store`] 负责（截断/位翻转直接报错）。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn domain_restore(
        &mut self,
        frame: FrameId,
        store: &crate::domain_store::DomainStore,
    ) -> Result<(), crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        let (index, edge_exp) = {
            let slot = self
                .domains
                .slot(frame)
                .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
            (slot.index.clone(), slot.edge_exp)
        };
        let archive = store.load(&index, edge_exp)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.apply_domain_archive(archive)
    }

    /// **从绝对文件路径读回归档并恢复**，同时**报告时间缺口**（[ADR-0057]）。
    ///
    /// 不做补算：只把状态装回归档时刻，并告诉调用方「这个域落后了多少」。补算是
    /// 显式的下一步（[`Self::domain_restore_and_catch_up_from`]），因为它是
    /// **有代价的**（要跑物理），不该被藏在一次「读档」里。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub fn domain_restore_from(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        let archive = store.load_archive_from(path)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.restore_and_report(archive, None)
    }

    /// **读档 + 补算到世界现在**（[ADR-0057]）。
    ///
    /// 域被卸载了 Δt 秒，重载时它的天体还停在卸载那一刻。这条入口把 Δt 补上，
    /// 让域内的系统回到「和世界其余部分同一时刻」。
    ///
    /// 补算方式是**受控地跑物理**：只让这个域里的体参与积分，其余体暂时冻成
    /// `Fixed`，然后按世界的 `dt` 分步推进 Δt。补算消耗的是**积压**，不推进世界
    /// 时钟（推进完把时钟写回读档时的值）——「补历史」与「走现在」是两件事。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub fn domain_restore_and_catch_up_from(
        &mut self,
        frame: FrameId,
        path: &std::path::Path,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        crate::domain_store::DomainStore::ensure_absolute(path).map_err(StoreError::Io)?;
        let store = crate::domain_store::DomainStore::new(path.parent().unwrap_or(path));
        let archive = store.load_archive_from(path)?;
        if archive.frame != frame {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        }
        self.restore_and_report(archive, Some(()))
    }

    /// 读档并（可选）补算。`catch_up` 是 `Some(())` 时执行补算。
    fn restore_and_report(
        &mut self,
        archive: crate::domain_store::DomainArchive,
        catch_up: Option<()>,
    ) -> Result<crate::domain_store::DomainRestoreReport, crate::domain_store::StoreError> {
        let archive_micros = archive.timestamp;
        let frame = archive.frame;
        self.apply_domain_archive(archive)?;
        let world_micros = self.timestamp_micros;
        // 用**整数**算缺口：两个时刻都是 i64，减法没有舍入，也不会因为
        // 「大时刻相减」丢精度。
        let gap_micros = world_micros.saturating_sub(archive_micros);
        let mut outcome = crate::domain_store::CatchUpOutcome::none();
        if catch_up.is_some() && gap_micros > 0 {
            outcome = self.domain_catch_up(frame, gap_micros)?;
        }
        Ok(crate::domain_store::DomainRestoreReport {
            archive_micros,
            world_micros,
            gap_micros,
            caught_up: outcome.moved(),
            catch_up_steps: outcome.steps,
            truncated: outcome.truncated,
            sub_dt: outcome.sub_dt,
        })
    }

    /// 把一个**已加载**的域从当前状态往前推进 `gap_micros`（微秒），只动它自己的体。
    ///
    /// 实现：把域外的体临时冻成 `Fixed`，按世界 `dt` 分步 `step`，再把体型还回去，
    /// 最后**把世界时钟写回**（补算消耗积压，不推进时间轴）。
    ///
    /// 步数上限 [`MAX_CATCH_UP_STEPS`]：超长缺口会退化成大步长，精度下降——这条路
    /// 径是「离线补齐」的量级，真正跨月/跨年的传播该用解析模型，不是逐 dt 硬跑。
    ///
    /// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
    pub fn domain_catch_up(
        &mut self,
        frame: FrameId,
        gap_micros: i64,
    ) -> Result<crate::domain_store::CatchUpOutcome, crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;
        if gap_micros <= 0 {
            return Ok(crate::domain_store::CatchUpOutcome::none());
        }
        // 缺口只在**这一步**换算成秒：i64 → f64 是精确的（≤ 2^53 µs 全部可表示），
        // 而且除法只做一次，不会累积。
        let gap = seconds_from_micros(gap_micros);
        let ids = self.subtree_frames(frame)?;
        let in_subtree: std::collections::BTreeSet<FrameId> = ids.into_iter().collect();
        // 域内要推进的体。
        let mut movers: std::collections::HashSet<RigidBodyHandle> =
            std::collections::HashSet::new();
        for h in self.frames.framed_handles().to_vec() {
            if let Some(st) = self.frames.state(h)
                && in_subtree.contains(&st.frame)
            {
                movers.insert(h);
            }
        }
        if movers.is_empty() {
            return Ok(crate::domain_store::CatchUpOutcome::none());
        }

        // 其余全部冻住：不然「补一个域」会顺手把别的域推一遍。
        //
        // **必须同时存下速度**：Rapier 在 `set_body_type(Fixed)` 里会直接
        // `self.vels = RigidBodyVelocity::zero()`。只还原体型的话，域外的
        // 飞船/卫星（根帧动态体）会在每次补算后**永久失速**——它们没有带帧，
        // 没有任何后续路径会重建速度——然后从 0 被引力重新加速，轨道形状全错，
        // 而 `caught_up` 照样报 `true`。
        let all: Vec<RigidBodyHandle> = self.bodies.iter().map(|(h, _)| h).collect();
        let mut frozen: Vec<(RigidBodyHandle, RigidBodyType, Vector, Vector)> = Vec::new();
        for h in all {
            if movers.contains(&h) {
                continue;
            }
            let Some(b) = self.bodies.get(h) else {
                continue;
            };
            let ty = b.body_type();
            // 同 `domain_unload`：KPB 也要冻。补算只该推进域内的体——让域外的
            // KPB 在补算期间被 `next_kinematic_position` 推着走，等于把「别的域
            // 的时间」也推了一遍。
            if matches!(
                ty,
                RigidBodyType::Dynamic
                    | RigidBodyType::KinematicVelocityBased
                    | RigidBodyType::KinematicPositionBased
            ) {
                frozen.push((h, ty, b.linvel(), b.angvel()));
            }
        }
        for (h, ..) in &frozen {
            if let Some(b) = self.bodies.get_mut(*h) {
                b.set_body_type(RigidBodyType::Fixed, true);
            }
        }

        // 分步推进。步数取「按世界 dt 走完」与上限的较小者。
        let base_dt = self.integration_parameters.dt;
        let base_dt = if base_dt.is_finite() && base_dt > 0.0 {
            base_dt
        } else {
            gap
        };
        let wanted = (gap / base_dt).ceil();
        // 截断**必须上报**：caught_up == true 只说「跑了步」，不说「追平了」。
        // 落后 33 天在 1 s 步长下要 280 万步，被截到 4096 步后 sub_dt 是几百秒，
        // 那是一次大步长的粗算。宿主据此决定继续补还是接受近似。
        let truncated = wanted.is_finite() && wanted > MAX_CATCH_UP_STEPS as f64;
        let steps = if wanted.is_finite() && wanted >= 1.0 {
            (wanted as u64).min(MAX_CATCH_UP_STEPS as u64) as u32
        } else {
            1
        };
        let sub_dt = gap / steps as f64;
        let clock = self.timestamp_micros;
        for _ in 0..steps {
            self.step(sub_dt);
        }
        // 补算消耗的是积压：时钟回到读档时刻（域现在正好在这个时刻上）。
        // 直接赋回**读档时的整数刻度**，而不是「减去走过的秒数」——后者会重新引入
        // 浮点误差，把补算的总账算偏。
        self.timestamp_micros = clock;

        // 解冻：体型 + **速度**一起还原（见上面的注释：`set_body_type(Fixed)`
        // 会清零速度，不还原就等于把这些体永久停了）。
        for (h, ty, linvel, angvel) in frozen {
            if let Some(b) = self.bodies.get_mut(h) {
                b.set_body_type(ty, true);
                b.set_linvel(linvel, true);
                b.set_angvel(angvel, true);
            }
        }
        let _ = StoreError::Frame; // 保持 `StoreError` 在作用域内的显式引用
        Ok(crate::domain_store::CatchUpOutcome {
            steps,
            truncated,
            sub_dt,
        })
    }

    /// 把整个世界抓成一份**自包含**快照（配置 + 帧图 + 体定义 + 引力源）。
    ///
    /// 与 [`Self::build_domain_archive`] 的区别：那条只管一个域，且**不存体定义**，
    /// 所以只能同进程读回。这条连体的定义（质量、主惯量、体型、阻尼、`gravity_scale`）
    /// 一起存，于是「存盘 → 进程退出 → 新进程读回 → 继续跑」成立。
    ///
    /// 不存碰撞体（`mps-cosmos` 从不创建 collider）与半径（刚体上只留派生惯量，
    /// 半径读不回来；硬存就得反解 `I = 2/5·m·r²`，在 `r` 很小时数值不稳）。
    pub fn build_world_archive(&self) -> crate::world_store::WorldArchive {
        use crate::world_store::{
            ArchivedBody, ArchivedCelestial, ArchivedFrame, ArchivedNBody, WorldArchive,
        };
        let graph = self.frames.graph();

        let mut ids: Vec<FrameId> = (0..graph.len() as u32)
            .map(FrameId::from_index)
            .filter(|id| graph.frame(*id).is_some())
            .collect();
        ids.sort_by_key(|id| id.index());
        let mut frames = Vec::with_capacity(ids.len());
        for id in ids {
            let Some(f) = graph.frame(id) else { continue };
            frames.push(ArchivedFrame {
                id,
                parent: f.parent(),
                level: f.level(),
                name: f.name().map(str::to_owned),
                origin: f.origin(),
                rotation: f.rotation(),
                omega: f.angular_velocity(),
                sector: f.sector(),
                domain: f.domain_entry().map(|e| (*e.encoded(), e.edge_exp())),
            });
        }

        let mut bodies = Vec::with_capacity(self.bodies.len());
        for (handle, b) in self.bodies.iter() {
            let mprops = b.mass_properties();
            let local = &mprops.local_mprops;
            // **卸载态的域要先查缓存**：`domain_unload` 把域内的动态体冻成了
            // `Fixed`。直接读活体的 `body_type` 会把「冻结」当成定义存进快照，冷启动
            // 之后那些体就永久静止——而且没有任何错误。缓存里存的是卸载**前**的
            // 体型与权威状态，那才是真定义（见 `DomainCache` 的文档）。
            // 同一个体可能同时出现在**祖先域**与**子域**的缓存里（嵌套域是可达的：
            // `set_domain` 不检查层级，用 `add_child_spinning` 建子帧再设域就行）。
            // `find_map` 取第一个匹配 = 由**注册顺序**决定胜者，而祖先域那份
            // `body_type` 可能是「子域冻结之后」读到的 `Fixed` → 该体永久静止。
            //
            // 所以取**最具体**的域（含该体的帧路径最深的那份 cache）；同深度时
            // 保持注册顺序，行为确定。
            let cached = {
                let graph = self.frames.graph();
                let mut best: Option<(u32, (Position, Vector, RigidBodyType))> = None;
                for f in self.domains.frames() {
                    if !self.domains.is_unloaded(f) {
                        continue;
                    }
                    let Some(cache) = self.domains.slot(f).and_then(|s| s.cache.as_ref()) else {
                        continue;
                    };
                    let Some((_, pos, vel, _angvel, ty)) =
                        cache.bodies.iter().find(|(h, ..)| *h == handle)
                    else {
                        continue;
                    };
                    let depth = graph.depth(f).unwrap_or(0);
                    if best.is_none_or(|(d, _)| depth > d) {
                        best = Some((depth, (*pos, *vel, *ty)));
                    }
                }
                best.map(|(_, v)| v)
            };
            let (frame, position, velocity) = match self.frames.state(handle) {
                Some(st) => (Some(st.frame), st.position, st.velocity),
                None => (None, Position::from_vector(b.translation()), b.linvel()),
            };
            let (position, velocity) = match cached {
                Some((pos, vel, _)) => (pos, vel),
                None => (position, velocity),
            };
            bodies.push(ArchivedBody {
                handle,
                body_type: cached.map_or_else(|| b.body_type(), |(.., ty)| ty),
                mass: local.mass(),
                principal_inertia: local.principal_inertia(),
                gravity_scale: b.gravity_scale(),
                linear_damping: b.linear_damping(),
                angular_damping: b.angular_damping(),
                local_com: local.local_com,
                frame,
                position,
                velocity,
                angular_velocity: b.angvel(),
                // 姿态是**状态**，不是定义：它随积分变化，但必须存——不存的话
                // 恢复出来的体一律「正立」，而惯量是各向异性的，J2 力矩 / 光压
                // 面积 / 指向都从错误姿态起算，轨迹慢慢分叉且不报错。
                rotation: *b.rotation(),
            });
        }
        bodies.sort_by_key(|b| b.handle.into_raw_parts());

        let n_body = self
            .n_body_sources
            .iter()
            .map(|n| ArchivedNBody {
                handle: n.handle,
                gm: n.gm,
                points: n.points.iter().map(|p| (p.local_offset, p.gm)).collect(),
                bounding_radius: n.bounding_radius,
                near_field_factor: n.near_field_factor,
            })
            .collect();

        let celestials = self
            .celestials
            .iter()
            .map(|c| {
                // 身份解析：太阳系天体走 `body_id`，恒星/系外行星走类别 + 名字。
                // 两张静态表里都没有的体（宿主自己构造的）没有可表达的归档形式，
                // 用 `CELESTIAL_ID_UNKNOWN` 且不带名字——还原时会明确报错，而不是
                // 静默换成另一个天体。
                let (body_id, body_kind, body_name) =
                    match crate::world_store::celestial_identity(c.body) {
                        Some(crate::world_store::CelestialIdentity::Solar(id)) => (id, None, None),
                        Some(crate::world_store::CelestialIdentity::Named(kind, name)) => (
                            crate::world_store::CELESTIAL_ID_UNKNOWN,
                            Some(kind),
                            Some(name),
                        ),
                        None => (crate::world_store::celestial_id_of(c.body), None, None),
                    };
                ArchivedCelestial {
                    body_id,
                    body_kind,
                    body_name,
                    position: c.position,
                    frame: c.frame,
                    max_sh_degree: c.max_sh_degree,
                    enabled: c.enabled,
                    j_zonal: c.j_zonal_zonals,
                    j_zonal_n: c.j_zonal_n,
                }
            })
            .collect();

        WorldArchive {
            timestamp: self.timestamp_micros,
            dt: self.integration_parameters.dt,
            gravity: self.gravity,
            solver_iterations: self.integration_parameters.num_solver_iterations as u32,
            ccd_substeps: self.integration_parameters.max_ccd_substeps as u32,
            n_body_softening_sq: self.n_body_softening_sq,
            integrator: crate::world_store::integrator_code(self.orbit_integration),
            verlet_substeps: self.verlet_substeps,
            frames,
            bodies,
            n_body,
            celestials,
            // 注册表本身是世界状态：丢了它，卸载态的域在冷启动后「消失」，
            // 而它们在快照里存的是冻结体型（上面对 `cached` 的处理已把体型修回真值，
            // 但「哪些域是卸载态」这条信息只能从这里来）。
            domains: self
                .domains
                .frames()
                .map(|frame| crate::world_store::ArchivedDomainSlot {
                    frame,
                    loaded: self.domains.is_loaded(frame).unwrap_or(true),
                })
                .collect(),
            // arena 是宿主映射的输出通道，不是世界状态：只记容量，恢复时按同样
            // 规格重建一块空的。把旧内容拷过去会让宿主看到上个进程的陈旧读数。
            arena: self
                .shared_arena
                .as_ref()
                .map(|a| (a.max_bodies(), a.max_commands())),
            // 物理环境配置（v4）：这几项都会改变力律，缺一个就从第一步开始偏。
            sun_position: self.sun_position,
            central_body: self.central_body.map(crate::world_store::celestial_id_of),
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: crate::world_store::relativistic_code(
                self.relativistic_correction,
            ),
        }
    }

    /// 按快照**冷启动**：把这台世界重置成快照里的样子。
    ///
    /// 与 [`Self::apply_domain_archive`] 的区别：这条会**先清空**现有帧图/体/引力源。
    /// 「读档」的语义是「变成那个世界」，不是「把那个世界合并进来」——后者在句柄
    /// 冲突时只会产生一个谁都解释不清的混合体。
    ///
    /// 暂不恢复的部分写在 `WorldArchive` 的文档里；体上是按 `mass + principal_inertia`
    /// 重建的，所以质量属性逐位一致，不需要半径。
    pub fn restore_world(
        &mut self,
        archive: &crate::world_store::WorldArchive,
    ) -> Result<(), crate::world_store::WorldStoreError> {
        // **原子性**：先在克隆体上做完全部重建，成功了才换回 `self`。
        //
        // 原地重建的问题：中途任何一处 `?` 都会把世界留在半成品状态，而 FFI 只回
        // 一个错误码。调用方按契约以为「拒绝 = 没动」，实际拿到的是一个看起来
        // 合法、内容半旧的另一种世界——那比直接失败难查得多。
        //
        // 代价是一次深拷贝（`CosmosWorld` 本来就为快照/回滚实现了 `Clone`）。
        let mut staged = self.clone();
        staged.restore_world_in_place(archive)?;
        *self = staged;
        Ok(())
    }

    /// 读档的**实际实现**（原地）。只应由 [`Self::restore_world`] 调用——它负责
    /// 事务语义。
    fn restore_world_in_place(
        &mut self,
        archive: &crate::world_store::WorldArchive,
    ) -> Result<(), crate::world_store::WorldStoreError> {
        use crate::world_store::WorldStoreError;

        // --- 配置 ---
        let Some(integrator) = crate::world_store::integrator_from_code(archive.integrator) else {
            return Err(WorldStoreError::UnknownIntegrator(archive.integrator));
        };
        self.orbit_integration = integrator;
        self.verlet_substeps = archive.verlet_substeps;
        self.n_body_softening_sq = archive.n_body_softening_sq;
        self.integration_parameters.dt = archive.dt;
        self.gravity = archive.gravity;
        self.integration_parameters.num_solver_iterations = archive.solver_iterations as usize;
        // `ccd_substeps` 进了档、过了校验、被解出来——然后就丢掉了。不还原的话
        // 冷启动后 CCD 子步数回到「当前世界」的值（通常是默认），高速再入/近距
        // 交会的穿透判定会静默变松。
        self.integration_parameters.max_ccd_substeps = archive.ccd_substeps as usize;
        // 物理环境（v4）：太阳方向、中心天体、自适应子步、相对论阶数——每一项都会
        // 改变力律，不还原就等于用「当前世界」的旧值跑新世界。
        self.sun_position = archive.sun_position;
        let Some(rel) = crate::world_store::relativistic_from_code(archive.relativistic_correction)
        else {
            return Err(WorldStoreError::UnknownRelativistic(
                archive.relativistic_correction,
            ));
        };
        self.relativistic_correction = rel;
        self.adaptive_substeps = archive.adaptive_substeps;
        self.adaptive_tolerance = archive.adaptive_tolerance;
        self.central_body = match archive.central_body {
            Some(id) => {
                let Some(cid) = mps_formula::celestial_data::celestial_body_id_from_u32(id as u32)
                else {
                    return Err(WorldStoreError::UnknownCelestial(id));
                };
                Some(mps_formula::celestial_data::get_celestial_body(cid))
            }
            None => None,
        };
        self.timestamp_micros = archive.timestamp;

        // --- 清空 ---
        self.frames = crate::frame_scope::FrameScope::new();
        self.bodies = rapier3d::prelude::RigidBodySet::new();
        self.n_body_sources.clear();
        self.celestials.clear();
        // 域注册表也必须清：`DomainRegistry::register` 对已存在的帧直接返回
        // `false` 并**保留旧 cache**，随后对 `loaded == false` 的域调
        // `domain_unload` 会撞上 `Some(false) => return Ok(())` 早退——不冻结、
        // 不刷新。结果是「注册表说该域已卸载，但域内体是动态的、还在积分」，
        // 而且旧 cache 里是**上个世界**的句柄，会让新世界的同下标体继承陈旧状态。
        self.domains = crate::domain_registry::DomainRegistry::new();
        // 按 arena 下标存的扰动配置同样不属于新世界：不清的话，第 3 号体会继承
        // 上个世界第 3 号体的阻力/光压/潮汐配置，而它根本不是同一颗卫星。
        self.perturbations.clear();

        // --- 帧图：按 id 升序（父先于子）---
        for af in &archive.frames {
            let level = af.level;
            let id = match (af.parent, level) {
                (None, Some(lv)) => self.frames.graph_mut().add_root_leveled(lv),
                (None, None) => self.frames.graph_mut().add_root(),
                (Some(parent), Some(lv)) => self
                    .frames
                    .graph_mut()
                    .add_child_leveled(parent, af.origin, None, af.omega, lv)
                    .map_err(WorldStoreError::Frame)?,
                (Some(parent), None) => self
                    .frames
                    .graph_mut()
                    .add_child_spinning(parent, af.origin, None, af.omega)
                    .map_err(WorldStoreError::Frame)?,
            };
            if id != af.id {
                return Err(WorldStoreError::FrameIdMismatch {
                    expected: af.id.index(),
                    got: id.index(),
                });
            }
            let g = self.frames.graph_mut();
            g.set_origin(af.id, af.origin);
            g.set_rotation(af.id, af.rotation);
            g.set_angular_velocity(af.id, af.omega);
            // 这两个 setter 会**拒绝**非法值（`edge_exp > 1023`、索引不可表示）并返回
            // false。丢掉返回值就是静默丢身份：世界照样建起来、动力学照样对，但
            // `Frame::sector()` / `Frame::domain()` 变 `None`，宿主按区块/域加载卸载
            // 就失灵——而且没有任何数值会报错。所以这里必须把拒绝当失败处理。
            //
            // （这条是本模块第一版真犯过的错：篡改 `edge_exp = 5000` 的快照，
            // `restore_world` 返回 `Ok` 而星域归属消失了。）
            if let Some((idx, edge_exp)) = af.sector
                && !g.set_sector(af.id, idx, edge_exp)
            {
                return Err(WorldStoreError::Frame(
                    crate::frames::FrameError::SectorIndexOutOfRange,
                ));
            }
            if let Some((bytes, edge_exp)) = &af.domain {
                let index = crate::domain::DomainIndex::from_bytes(bytes);
                if !g.set_domain(af.id, index, *edge_exp) {
                    return Err(WorldStoreError::Frame(
                        crate::frames::FrameError::DomainIndexOutOfRange,
                    ));
                }
            }
            g.set_name(af.id, af.name.as_deref());
        }

        // --- 体：按 mass + principal_inertia 重建 ---
        for ab in &archive.bodies {
            let mut builder = match ab.body_type {
                RigidBodyType::Dynamic => rapier3d::prelude::RigidBodyBuilder::dynamic(),
                RigidBodyType::Fixed => rapier3d::prelude::RigidBodyBuilder::fixed(),
                RigidBodyType::KinematicVelocityBased => {
                    rapier3d::prelude::RigidBodyBuilder::kinematic_velocity_based()
                }
                RigidBodyType::KinematicPositionBased => {
                    rapier3d::prelude::RigidBodyBuilder::kinematic_position_based()
                }
                // `SoftFrame` 不是宇宙世界会产生的体型；拒绝而不是猜一个近似的。
                RigidBodyType::SoftFrame => {
                    return Err(WorldStoreError::UnsupportedBodyType);
                }
            };
            builder = builder
                .translation(Vector::ZERO)
                .additional_mass_properties(rapier3d::prelude::MassProperties::new(
                    ab.local_com,
                    ab.mass,
                    ab.principal_inertia,
                ))
                .gravity_scale(ab.gravity_scale)
                .linear_damping(ab.linear_damping)
                .angular_damping(ab.angular_damping)
                .linvel(ab.velocity)
                .angvel(ab.angular_velocity)
                // 姿态必须一起重建：builder 默认是单位四元数，「正立」不等于存档时的
                // 姿态。各向异性惯量 + 自转的体从错误姿态起算会静默偏。
                //
                // **用 `pose` 而不是 `rotation`**：`RigidBodyBuilder::rotation` 收的是
                // 轴角向量（`AngVector`），不是四元数——把四元数喂进去不会报错，
                // 只会得到一个完全不同的朝向。`pose` 才接受 `Pose`（含四元数）。
                .pose(rapier3d::prelude::Pose::from_parts(
                    Vector::ZERO,
                    ab.rotation,
                ));
            let handle = self.insert_body(builder);
            if handle != ab.handle {
                return Err(WorldStoreError::HandleMismatch {
                    expected: ab.handle.into_raw_parts(),
                    got: handle.into_raw_parts(),
                });
            }
            match ab.frame {
                Some(frame) => {
                    self.frames
                        .assign_local(ab.handle, frame, ab.position, ab.velocity)
                        .map_err(WorldStoreError::Frame)?;
                }
                None => {
                    self.frames.detach(ab.handle);
                    if let Some(b) = self.bodies.get_mut(ab.handle) {
                        b.set_translation(ab.position.to_vector(), true);
                    }
                }
            }
        }

        // --- 引力源 ---
        for n in &archive.n_body {
            self.n_body_sources.push(crate::gravity::NBodySource {
                handle: n.handle,
                gm: n.gm,
                points: n
                    .points
                    .iter()
                    .map(|(offset, gm)| crate::gravity::MassPoint {
                        local_offset: *offset,
                        gm: *gm,
                    })
                    .collect(),
                bounding_radius: n.bounding_radius,
                near_field_factor: n.near_field_factor,
            });
        }

        // --- 天体源 ---
        for c in &archive.celestials {
            // 身份解析：太阳系天体走 `body_id`，恒星/系外行星走类别 + 名字。
            //
            // 名字在当前表里找不到时报错而不是猜：静默换成另一个天体会让一个
            // 存档在升级后悄悄改变动力学，那比读档失败糟糕得多。
            let identity = match (&c.body_kind, &c.body_name) {
                (Some(kind), Some(name)) => {
                    crate::world_store::CelestialIdentity::Named(*kind, name.clone())
                }
                _ => crate::world_store::CelestialIdentity::Solar(c.body_id),
            };
            let Some(body) = crate::world_store::celestial_by_identity(&identity) else {
                return Err(match &identity {
                    crate::world_store::CelestialIdentity::Solar(id) => {
                        WorldStoreError::UnknownCelestial(*id)
                    }
                    crate::world_store::CelestialIdentity::Named(_, name) => {
                        WorldStoreError::UnknownCelestialName(name.clone())
                    }
                });
            };
            let mut src = crate::gravity::CelestialSource::new(body, c.max_sh_degree);
            src.position = c.position;
            src.frame = c.frame;
            src.enabled = c.enabled;
            src.j_zonal_zonals = c.j_zonal;
            src.j_zonal_n = c.j_zonal_n;
            self.add_celestial(src);
        }

        // --- 域注册表 ---
        //
        // 必须先登记再定加载态：`domain_unload` 要求帧已登记。对 `loaded == false`
        // 的域重新冻结一次，让「卸载态」这个状态本身也活过来——否则那些域里的体在
        // 恢复后是动态的（上面已把体型修回真值），但注册表说「没这个域」，
        // 宿主按域加载/卸载会拿到 `None`，而且 `domain_unloaded_count` 会归零。
        for d in &archive.domains {
            self.domain_register(d.frame)
                .map_err(WorldStoreError::Frame)?;
        }
        for d in &archive.domains {
            if !d.loaded {
                self.domain_unload(d.frame)
                    .map_err(WorldStoreError::Frame)?;
            }
        }

        // --- 共享 arena（只按容量重建空块）---
        //
        // 顺序放在最后：create_shared_arena 会清 arena_idx_map，而上面恢复体时
        // 可能已经填过它。先建 arena 再恢复体会让映射在 flush 之前就失效。
        self.destroy_shared_arena();
        if let Some((max_bodies, max_commands)) = archive.arena
            && !self.create_shared_arena(max_bodies, max_commands)
        {
            return Err(WorldStoreError::ArenaRejected {
                max_bodies,
                max_commands,
            });
        }

        self.sync_framed_root_views();
        Ok(())
    }

    /// 把一份归档装回世界（`domain_restore` / `domain_restore_from` 共用）。
    ///
    /// 与[进程内 `domain_load`](Self::domain_load) 的区别：那条要求帧已经存在
    /// （只恢复状态），这条**会补建缺失的帧**——归档是自包含的。
    fn apply_domain_archive(
        &mut self,
        archive: crate::domain_store::DomainArchive,
    ) -> Result<(), crate::domain_store::StoreError> {
        use crate::domain_store::StoreError;

        // 1) 补建缺失的帧。归档按 id 升序，父帧一定先出现，所以一趟就够。
        for af in &archive.frames {
            if self.frames.graph().frame(af.id).is_some() {
                continue;
            }
            let parent = af
                .parent
                .ok_or(StoreError::Frame(FrameError::UnknownFrame))?;
            let rot = (af.rotation != Rotation::IDENTITY).then_some(af.rotation);
            let new_id = match af.level {
                Some(lv) => self
                    .frames
                    .graph_mut()
                    .add_child_leveled(parent, af.origin, rot, af.omega, lv)?,
                None => self
                    .frames
                    .graph_mut()
                    .add_child_spinning(parent, af.origin, rot, af.omega)?,
            };
            // 帧号必须对得上：对不上说明归档与本世界的帧表已经不同源。
            if new_id != af.id {
                return Err(StoreError::Frame(FrameError::UnknownFrame));
            }
        }

        // 1.5) **格点身份必须与注册表一致**。
        //
        // 归档里的 index/edge_exp 进了校验和（文件没坏），但以前**从不与
        // 注册表比对**——于是「来自另一个格点单元、恰巧用同一个帧号」的档案会被
        // 照样装进去：域归属静默不一致，而动力学完全正常。存档的语义是「恢复
        // 那个域」，不是「恢复那个帧号」。
        if let Some(slot) = self.domains.slot(archive.frame)
            && (slot.index != archive.index || slot.edge_exp != archive.edge_exp)
        {
            return Err(StoreError::Frame(FrameError::DomainIndexOutOfRange));
        }

        // 2) 状态与语义（**含已存在的帧**：恢复是「设置成录制值」，不是「缺了才建」）。
        for af in &archive.frames {
            let g = self.frames.graph_mut();
            g.set_origin(af.id, af.origin);
            g.set_rotation(af.id, af.rotation);
            g.set_angular_velocity(af.id, af.omega);
            // 与 `restore_world` 同一条：`set_sector` 会拒绝非法值并返回 `false`，
            // 丢掉返回值就是静默丢身份（世界建起来、动力学对，但 `sector()` 变
            // `None`，按区块加载/卸载失灵）。域档这条路径以前没修。
            if let Some((idx, edge_exp)) = af.sector
                && !g.set_sector(af.id, idx, edge_exp)
            {
                return Err(StoreError::Frame(FrameError::SectorIndexOutOfRange));
            }
            g.set_name(af.id, af.name.as_deref());
        }

        // 3) 体：登记到帧 + 帧内权威状态 + 体型。
        for ab in &archive.bodies {
            if self.bodies.get(ab.handle).is_none() {
                return Err(StoreError::Frame(FrameError::UnknownFrame));
            }
            self.frames
                .assign_local(ab.handle, ab.frame, ab.position, ab.velocity)?;
            if let Some(b) = self.bodies.get_mut(ab.handle) {
                b.set_body_type(ab.body_type, true);
            }
        }

        // 4) 该域现在是加载态（状态在仿真里，进程内缓存为空）。
        let Some(slot) = self.domains.slot_mut(archive.frame) else {
            return Err(StoreError::Frame(FrameError::UnknownFrame));
        };
        slot.cache = None;
        // 帧内状态变了，根帧缓存视图要跟着刷新，否则宿主读到的 translation 是旧的。
        self.sync_framed_root_views();
        Ok(())
    }

    /// 一个带帧刚体**所属的两级区块**（星域 + 宇宙域），一次父链走完（[ADR-0056]）。
    ///
    /// 两级**各自取最近的祖先**：一个体可能挂在行星帧下，它的最近星域祖先和最近
    /// 宇宙域祖先是同一串父链上**不同深度**的两个帧（域在星系之上、星域在星系
    /// 之下）。所以不能「找到第一个就收工」，要分别记录、都找到才停。
    ///
    /// 一次遍历同时给出两者，是为了让 `flush_all_bodies` 的每体开销保持一次指针
    /// 追逐（≤ `MAX_FRAME_DEPTH` 跳），而不是两级各走一遍。
    ///
    /// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
    pub fn enclosing_chunk<'a>(
        frames: &'a crate::frame_scope::FrameScope,
        domains: &crate::domain_registry::DomainRegistry,
        handle: RigidBodyHandle,
    ) -> crate::arena::ChunkRef<'a> {
        let mut out = crate::arena::ChunkRef::EMPTY;
        let Some(state) = frames.state(handle) else {
            return out;
        };
        let graph = frames.graph();
        let mut cur = Some(state.frame);
        let mut domain_frame = None;
        while let Some(id) = cur {
            let Some(f) = graph.frame(id) else {
                break;
            };
            if out.sector.is_none()
                && let Some(s) = f.sector()
            {
                out.sector = Some(s);
            }
            if out.domain.is_none()
                && let Some(d) = f.domain_entry()
            {
                out.domain = Some(d);
                domain_frame = Some(id);
            }
            if out.sector.is_some() && out.domain.is_some() {
                break;
            }
            cur = f.parent();
        }
        // 已卸载的域不上传：宿主因此不为它占 arena 镜像内存。没登记的域按「加载」
        // 处理——注册表缺项不该让体从宿主眼里消失。
        out.hidden = domain_frame.is_some_and(|id| domains.is_unloaded(id));
        out
    }

    /// 把当前帧作用域状态**导出成录制段**：`(scopes, attaches, domains)`。
    ///
    /// 帧表按 id 升序；`scope[0] = id + 1`（`0` 保留给「无」），
    /// `scope[1] = parent_id + 1`（`0` = 根）。attach 用 `f64::from_bits` 打
    /// packed 句柄，后跟 `frame_id + 1` 与**帧内**坐标/速度。
    ///
    /// **三段的长度与形状都必须一起喂**给录制端（`debug_recording_push_frame_*`）。
    /// 域段（v5）不能省：只喂 scope/attach 的话，录出来的帧会丢掉域归属，而动力学
    /// 依然逐位一致——这种缺失不会让任何数值测试变红，只会让宿主按域加载/卸载失灵。
    ///
    /// 返回 3 元组而不是 2 元组，是刻意的：加域段时改签名能让每一处调用点都编译
    /// 失败一次，而不是静默继续用旧形状。
    pub fn encode_frame_recording(
        &self,
    ) -> (
        Vec<[f64; crate::frame_replay::SCOPE_SLOTS]>,
        Vec<[f64; crate::frame_replay::ATTACH_SLOTS]>,
        Vec<[f64; crate::frame_replay::DOMAIN_SLOTS]>,
    ) {
        use crate::frame_replay::{ATTACH_SLOTS, DOMAIN_SLOTS, SCOPE_SLOTS};
        let graph = self.frames.graph();
        let mut scopes = Vec::new();
        let mut domains = Vec::new();
        // 帧表按 id 升序（FrameId 就是下标，天然有序；这里显式排序以防将来变）。
        let mut ids: Vec<FrameId> = (0..graph.len() as u32)
            .map(FrameId::from_index)
            .filter(|id| graph.frame(*id).is_some())
            .collect();
        ids.sort_by_key(|id| id.index());
        for id in ids {
            let Some(f) = graph.frame(id) else { continue };
            // **父相对量**（`Frame` 自己的表示），不是 `origin_in_root`。
            // 根相对量靠沿链乘/加重算，重算不是逐位可逆的（会掉 ulp）；父相对量
            // 是直接拷贝，回放才能逐位一致（ADR-0053）。
            let origin = f.origin();
            let rotation = f.rotation();
            let omega = f.angular_velocity();
            let mut slot = [0.0f64; SCOPE_SLOTS];
            slot[0] = id.index() as f64 + 1.0;
            slot[1] = f.parent().map_or(0.0, |p| p.index() as f64 + 1.0);
            slot[2] = origin.xyz().0;
            slot[3] = origin.xyz().1;
            slot[4] = origin.xyz().2;
            slot[5] = rotation.x;
            slot[6] = rotation.y;
            slot[7] = rotation.z;
            slot[8] = rotation.w;
            slot[9] = omega.x;
            slot[10] = omega.y;
            slot[11] = omega.z;
            // 星域区块元数据（v4，ADR-0055）：槽 12 是 `edge_exp + 1`，`0` = 不是
            // 区块。索引是 i128，但精确半径 2^52 以内 f64 逐位精确，所以无损。
            if let Some((index, edge_exp)) = f.sector() {
                slot[12] = edge_exp as f64 + 1.0;
                slot[13] = index.x as f64;
                slot[14] = index.y as f64;
                slot[15] = index.z as f64;
            }
            scopes.push(slot);

            // 宇宙域（v5，ADR-0056）走**独立段**：索引 96 字节，塞不进 16 槽的
            // scope，而且 256 位索引不能用 `as f64`（会丢高位）也不能用
            // `f64::from_bits`（负值补码以 `0xFF` 开头 → NaN）。见
            // `frame_replay::domain_halves`。
            if let Some(entry) = f.domain_entry() {
                let mut dslot = [0.0f64; DOMAIN_SLOTS];
                dslot[0] = id.index() as f64 + 1.0;
                dslot[1] = entry.edge_exp() as f64 + 1.0;
                dslot[2] = 1.0;
                let halves = crate::frame_replay::domain_halves(entry.encoded());
                dslot[3..3 + halves.len()].copy_from_slice(&halves);
                domains.push(dslot);
            }
        }

        let mut attaches = Vec::new();
        for h in self.frames.framed_handles() {
            let Some(state) = self.frames.state(*h) else {
                continue;
            };
            // 句柄走 C ABI 的 packed 编码（含 `+1` 偏移），与
            // `frame_replay::decode_attach` 的解读一致。
            let (idx, generation) = h.into_raw_parts();
            let packed = (((idx as u64) << 32) | generation as u64).wrapping_add(1);
            let (lx, ly, lz) = state.position.xyz();
            let mut slot = [0.0f64; ATTACH_SLOTS];
            slot[0] = f64::from_bits(packed);
            slot[1] = state.frame.index() as f64 + 1.0;
            slot[2] = lx;
            slot[3] = ly;
            slot[4] = lz;
            slot[5] = state.velocity.x;
            slot[6] = state.velocity.y;
            slot[7] = state.velocity.z;
            attaches.push(slot);
        }
        (scopes, attaches, domains)
    }

    /// 帧作用域只在「位置/速度由显式积子直接推进」的三种模式下成立。
    fn check_frame_integration_mode(&self) -> Result<(), FrameError> {
        if matches!(
            self.orbit_integration,
            OrbitIntegration::Verlet | OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8
        ) {
            Ok(())
        } else {
            Err(FrameError::UnsupportedIntegrationMode)
        }
    }

    /// 取消刚体的帧作用域（回到根帧老路径）。
    pub fn detach_frame(&mut self, handle: RigidBodyHandle) -> bool {
        let detached = self.frames.detach(handle).is_some();
        if detached {
            self.apply_frame_collision_groups();
        }
        detached
    }

    /// 把每个带帧体的帧内坐标换算回根帧，写进 `translation`（缓存视图同步）。
    ///
    /// 由 `step` 尾部与 [`Self::recenter`] 之后调用。帧内坐标是权威值，这里是
    /// **单向**同步：帧内 → 根帧。反方向（宿主改 `translation`）不支持——那会让
    /// 帧内坐标变成二等人。
    pub fn sync_framed_root_views(&mut self) {
        if !self.frames.is_active() {
            return;
        }
        for handle in self.frames.framed_handles().to_vec() {
            let Some(state) = self.frames.state(handle) else {
                continue;
            };
            if let Ok(root) = self.frames.root_position(handle, state)
                && let Some(b) = self.bodies.get_mut(handle)
            {
                b.set_translation(root.to_vector(), false);
            }
        }
    }

    /// 把边界闸门的结论落到 collider 的碰撞分组上（每帧一组，只与同帧作用）。
    ///
    /// `None`（不带帧）的体保持原有分组不动——这样「不用帧作用域」的世界
    /// 分组逐位不变。
    fn apply_frame_collision_groups(&mut self) {
        let updates: Vec<(
            rapier3d::prelude::ColliderHandle,
            rapier3d::prelude::InteractionGroups,
        )> = self
            .colliders
            .iter()
            .filter_map(|(ch, co)| {
                let parent = co.parent()?;
                self.frames.collision_groups_for(parent).map(|g| (ch, g))
            })
            .collect();
        for (ch, groups) in updates {
            if let Some(co) = self.colliders.get_mut(ch) {
                co.set_collision_groups(groups);
            }
        }
    }

    /// 测试/诊断用：本世界是否含有「不规则质量分布」n-body 源。由
    /// `refresh_n_body_sources` 每次重算，用于短路 `total_acceleration` 的近场
    /// 分支整体判定。生产路径不依赖；仅供集成测试验证该标志的正确性。
    pub fn has_irregular_sources(&self) -> bool {
        self.has_irregular_sources
    }

    /// 取所有天体引力源（只读）。
    pub fn celestials(&self) -> &[CelestialSource] {
        &self.celestials
    }

    /// 取内部 `RigidBodySet`（只读）——供外部诊断/快照用（如
    /// [`crate::integrator::snapshot_source_positions`] 需要遍历体位置）。
    pub fn bodies(&self) -> &RigidBodySet {
        &self.bodies
    }

    /// 测试/诊断用：按 arena index 取 per-body Kahan 累加态（`None` 表示该槽未
    /// 初始化，返回默认零态）。生产路径不依赖；仅供集成测试比对累加态。
    pub fn kahan_state_debug(
        &self,
        idx: usize,
    ) -> (mps_formula::math::KahanVec3, mps_formula::math::KahanVec3) {
        self.kahan_state.get(idx).and_then(|s| *s).unwrap_or((
            mps_formula::math::KahanVec3::default(),
            mps_formula::math::KahanVec3::default(),
        ))
    }

    /// 取 n-body 互引力的软化平方项（m²）。
    pub fn n_body_softening_sq(&self) -> f64 {
        self.n_body_softening_sq
    }

    /// 取太阳位置（光压参考）。
    pub fn sun_position(&self) -> Vector {
        self.sun_position
    }

    /// 浮动原点重定心：把整个世界平移 `-pivot`，使参考点 `pivot`（通常是主
    /// 飞船/玩家站的位置）回到原点附近。
    ///
    /// # 为什么是安全的（物理不变性）
    ///
    /// 本世界的所有力律都只依赖**相对**位置，且这一点由类型钉住
    /// （[ADR-0048](../../../docs/adr/0048-relative-quantities-in-force-laws.md) P0）：
    /// - 天体引力源有世界坐标 `CelestialSource::position`（默认锚定原点），
    ///   [`CelestialSource::offset_to`] 形成 `probe - source.position` 的
    ///   [`Offset`]；源与刚体**同时**平移后相对位移逐位不变；
    /// - n-body 互引力逐源 `Offset::between(r_j, probe)`——两边同减 offset 后
    ///   逐位不变；
    /// - 环境扰动（大气/光压/太阳风）只依赖 `probe - sun_position` 等相对量，
    ///   `sun_position` 一并平移后不变；
    /// - 速度、姿态、质量不受平移影响。
    ///
    /// # 覆盖的状态
    ///
    /// - 全体刚体 `translation`（含 `next_position` 同步，防 rapier
    ///   `advance_to_final_positions` 用旧大坐标覆盖）；
    /// - `sun_position`；
    /// - Kahan 长弧累加态（`*Kahan` 积子模式）：位置累加基线重置为平移后的
    ///   值、补偿项清零——这正是 recenter 的目的：丢掉大坐标下的旧补偿，
    ///   从新原点重建短坐标累加基线。速度累加态不动（速度不平移）。
    ///
    /// # 何时调用
    ///
    /// MC 服务器坐标进入 1e7 m 以上、或刚体位置出现明显精度抖动（broad-phase
    /// 包围盒抖动、相对矢量相消）时调用。建议以主飞船为 pivot，一次 `step`
    /// 边界之外调用（不要在 step 中途）。
    ///
    /// 本世界是否支持 recenter（即是否**没有**帧图）。
    ///
    /// 带帧世界里 [`Self::recenter`] 返回 `ZERO` 且不做任何改动。`ZERO` 本身与
    /// 「pivot 为零所以无操作」无法区分，所以需要这个查询来判定：宿主应当在
    /// 调 recenter 之前查它，而不是靠返回值猜。
    pub fn recenter_supported(&self) -> bool {
        self.frames.graph().is_empty()
    }
    /// # 带帧世界里**拒绝执行**（[ADR-0060]）
    ///
    /// 帧图非空时本方法**什么都不做**并返回 ZERO。三条理由：
    ///
    /// 1. **不需要**：带帧世界的精度由「帧内小坐标」保证（帧内永远是 1 AU /
    ///    1e3 km 量级），浮动原点存在的意义就是绕开大坐标，而分层已经做到了。
    /// 2. **不安全**：Sector / Domain 帧的原点由绝对格点索引算出
    ///    （FrameGraph::add_sector 用 SectorLattice::origin_of）。挪它会静默破坏
    ///    「帧原点 == 格点原点」这条不变量，而 sector_of / domain_of 的归属判断
    ///    依赖那条不变量。
    /// 3. **做不到**：origin_in_root 沿父链求和且**不含根帧**，所以「让所有帧的根
    ///    位置都偏移 offset」没有一致解——给每层都加就是 d × offset（实测深度 4
    ///    的帧偏移 -4e9 而期望 -1e9），只给根帧加则完全无效。
    ///
    /// 返回值 ZERO 是**可检测的**：调用方据此知道「没有平移发生」，而不是以为
    /// 已经重定心。（这正是「宁可拒绝也不猜」。）
    ///
    /// 平世界（无帧图）行为不变。
    ///
    /// # 返回
    ///
    /// 实际应用的平移量 offset = -pivot（所有位置 += offset）；ZERO = 没有平移。
    ///
    /// [ADR-0060]: ../../../docs/adr/0060-recenter-in-framed-worlds.md
    pub fn recenter(&mut self, pivot: Vector) -> Vector {
        // pivot 非有限时拒绝：平移 NaN/Inf 会把整个世界污染成 NaN。
        if !pivot.x.is_finite() || !pivot.y.is_finite() || !pivot.z.is_finite() {
            return Vector::ZERO;
        }
        if pivot == Vector::ZERO {
            return Vector::ZERO; // 无操作：不碰 Kahan 态
        }
        // 带帧世界拒绝：见方法文档的「三条理由」。**必须在任何修改之前返回**，
        // 否则刚体 translation 与 Kahan 基线会被改到一半。
        if !self.recenter_supported() {
            return Vector::ZERO;
        }
        let offset = -pivot;

        // 1. 全体刚体：translation（`set_translation` 同时同步 position 与
        //    next_position，显式积子路径不会被 rapier 用旧大坐标覆盖）。
        for (_, b) in self.bodies.iter_mut() {
            b.set_translation(b.translation() + offset, false);
        }

        // 2. 太阳位置（光压/太阳风方向参考）与**无帧**天体引力源一并平移——
        //    引力只依赖相对位矢 `pos - source.position`，两边同平移物理不变。
        //
        //    **带帧源不平移**：`CelestialSource::position` 在声明了 `frame` 时是
        //    **帧内**坐标（见 `localize_celestials_for`），帧原点由帧图定义、
        //    不随 `recenter` 移动。给它加根帧偏移会把它从「恒星中心」挪到
        //    `|pivot|` 之外——实测 30 个恒星源的 `position` 全部从 `ZERO` 变成
        //    `-1e9`，引力直接算错，而且没有任何报错。
        //
        //    这与刚体的处理是同一条规则：`recenter` 只挪**根帧视图**，帧内状态
        //    逐位不变（见 `recenter_moves_frames_not_frame_local_state`）。
        self.sun_position += offset;
        for src in &mut self.celestials {
            if src.frame.is_none() {
                src.position += offset;
            }
        }

        // 3. Kahan 位置累加基线：重锚到新原点（补偿项清零，见方法文档）。
        //    缓冲按 rapier 槽号对位，与写入侧 `explicit_substep` 的 key 一致。
        //    速度累加态不平移（速度是平移不变量），仅重锚基线（值不变 →
        //    等价于清一次补偿，数值上无跳变）。
        for (kp, kv) in self.kahan_state.iter_mut().flatten() {
            let p = kp.value();
            kp.set_value(mps_formula::ffi::Vec3 {
                x: p.x + offset.x,
                y: p.y + offset.y,
                z: p.z + offset.z,
            });
            let v = kv.value();
            kv.set_value(v);
        }

        // 4. 帧作用域（ADR-0050）：帧内坐标是权威值、是**小量**，平移世界不该
        //    动它；平移必须落在帧原点上。这样 recenter 与帧作用域互不干扰：
        //    第 1 步把 `translation`（根帧缓存视图）平移了，第 4 步把坐标系
        //    也平移同样的量，于是下一子步从帧内坐标投影出来的根帧坐标仍然
        //    正确。顺序无所谓——两步都只是加减 `offset`。
        // 第 4 步本来在这里平移帧原点。现在**整条 recenter 在带帧世界里拒绝**
        // （见函数开头），所以这一段不存在了——原因写在 [ADR-0060]：
        //
        // 帧原点锚定在**绝对格点索引**上（SectorLattice::origin_of /
        // DomainLattice::origin_of），挪它会让「帧原点 == 格点原点」这条不变量
        // 静默失效；而 origin_in_root 沿链求和，给每层都加 offset 会让深度 d
        // 的帧偏移 d × offset（实测深度 4 的帧偏移 -4e9 而期望 -1e9）。
        //
        // 带帧世界的精度由「帧内小坐标」保证，本来就不需要浮动原点。
        //
        // [ADR-0060]: ../../../docs/adr/0060-recenter-in-framed-worlds.md

        offset
    }

    /// 自动 recenter：以 `pivot`（通常是主飞船）当前位置为参考，仅当距世界
    /// 原点超过 `threshold` 时执行 [`Self::recenter`]。
    ///
    /// 返回 `(是否执行, offset)`：`executed = false` 时 offset 为 ZERO，
    /// 世界未动。`threshold <= 0` 或 pivot 无句柄/位置非有限时返回
    /// `(false, ZERO)`——调用方无需预检。
    ///
    /// 典型接法：每帧 step 之后调一次，threshold 取 1e7 m（f64 坐标精度
    /// 在 1e7 m 之外开始吃紧，见 `recenter` 方法文档）。
    pub fn auto_recenter(&mut self, pivot: RigidBodyHandle, threshold: f64) -> (bool, Vector) {
        let report = self.auto_recenter_report(pivot, threshold);
        (report.executed, report.offset)
    }

    /// [`Self::auto_recenter`] 的结构化回执版：除了 `executed`/`offset`，
    /// 还带 pivot 位置、触发时的距原点距离和打包句柄——宿主同步离线
    /// 玩家坐标 / 记遥测日志不用再自己查一遍 pivot。
    ///
    /// 未触发时 `offset` 为 ZERO、`pivot_position`/`distance` 仍有效
    /// （诊断「为什么没触发」用），`pivot_handle` 原样带回。
    pub fn auto_recenter_report(
        &mut self,
        pivot: RigidBodyHandle,
        threshold: f64,
    ) -> AutoRecenterReport {
        let mut report = AutoRecenterReport {
            executed: false,
            offset: Vector::ZERO,
            pivot_handle: {
                let (idx, generation) = pivot.into_raw_parts();
                ((idx as u64) << 32) | (generation as u64)
            },
            pivot_position: Vector::ZERO,
            distance: 0.0,
        };
        if !threshold.is_finite() || threshold <= 0.0 {
            return report;
        }
        let Some(p) = self.body_translation(pivot) else {
            return report;
        };
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            return report;
        }
        report.pivot_position = p;
        report.distance = p.length();
        if report.distance <= threshold {
            return report;
        }
        report.offset = self.recenter(p);
        report.executed = true;
        report
    }

    /// 取轨道积分模式（P2.18：clone_shallow 测试需要 introspect）。
    pub fn orbit_integration(&self) -> OrbitIntegration {
        self.orbit_integration
    }

    /// 取当前中心天体引用（P2.18：clone_shallow 测试需要 introspect）。
    pub fn central_body(&self) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
        self.central_body
    }

    /// 旧路径：力注入 → rapier 推进。
    ///
    /// 子步下的命令力语义：命令环在本子步序列的**第一**次调用前由 `step` drain
    /// 一遍（`drain_arena_commands` 把 AddForce/AddTorque 攒进 `arena_cmd_forces` /
    /// `arena_cmd_torques`），随后每个子步在 `reset_forces` 之后、`pipeline.step`
    /// 之前把缓存力/矩**重新施加**。否则第一子步之后 ring 已空，reset 会把命令力
    /// 清掉，命令冲量被静默截断到 1/N（MC 时间压缩 `cosmosWorldStep(60.0)` 即
    /// 触发）。缓存的力视为"该步总冲量"，每子步施加全量会把力变成 F/N·dt 的
    /// 冲量序列，总冲量仍为 F·dt —— 与单步 `add_force` + 一步 dt 等价。
    fn step_via_rapier_force(&mut self, dt: f64) {
        // 把 integration_parameters.dt 对齐到本次子步实际 dt；rapier.pipeline.step
        // 内部所有积分都读这个值。
        self.integration_parameters.dt = dt;
        // 0. 每步先清掉上一轮累积的 user_force。Rapier 不会自动重置
        //    add_force 累加进去的力（见 rapier `reset_forces` 文档）。
        //
        //    P1.12 / L3：复用 `scratch_tasks` 的动态体 handle 列表做 reset，避免
        //    每子步 `for b in self.bodies.iter_mut() { if b.is_dynamic() {...} }`
        //    把全体 body（含 fixed/kinematic）扫一遍做 `is_dynamic()` 过滤。当
        //    `cosmosWorldStep(world, 5.0)` 拆 N 子步（MC 轨道压缩推进常用）时，
        //    每子步从 O(total_bodies) 降到 O(dynamic_bodies) × `RigidBodySet::get_mut`
        //    （arena-idx O(1)）。仅重置"被 `apply_forces` 写过 user_force 的动态体"，
        //    fixed / kinematic 不会被 `add_force`，也不需要 reset。
        //
        //    调用顺序：`collect_dynamic_tasks` 把 scratch_tasks 落成动态体的
        //    `(handle, pos, vel, mass, p)` 后，`inject_forces_from_collected_tasks`
        //    复用同一份 scratch_tasks 做 force 注入 + reset。
        self.collect_dynamic_tasks();
        self.refresh_n_body_sources();
        for &(handle, _, _, _, _) in &self.scratch_tasks {
            // Arena 命令力/矩：`step` 已在本子步序列开始前 drain 进
            // `arena_cmd_forces` / `arena_cmd_torques`（reset 之前 drain 会被清零，
            // 见该函数注释）。这里在每个子步 reset 之后**重新施加**缓存力——命令
            // 力视作"本步持续作用的恒力 F"，每个子步全量施加，总冲量 F·dt 与单步
            // `add_force(F)` + 一步 dt 严格等价。按 rapier 槽号查缓存（与写侧
            // `drain_arena_commands` 同 key），handle 用真实代际，删除的体自然 miss。
            let key = handle.into_raw_parts().0 as usize;
            let cmd_f = self.arena_cmd_forces.get(key).copied().flatten();
            let cmd_t = self.arena_cmd_torques.get(key).copied().flatten();
            if let Some(b) = self.bodies.get_mut(handle) {
                b.reset_forces(false);
                b.reset_torques(false);
                if let Some(f) = cmd_f {
                    b.add_force(f, true);
                }
                if let Some(t) = cmd_t {
                    b.add_torque(t, true);
                }
            }
        }

        // 1. 计算并注入每体的合力（天体引力 + n-body + 环境扰动）—— 复用上方已
        //    collected 的 scratch_tasks，不再重调 collect/refresh（L3：子步切分
        //    下原 apply_forces 每 substep 跑两遍 collect，N=1000 卫星×4 substep ≈
        //    8000 重复浅扫/tick；现已减半）。
        self.inject_forces_from_collected_tasks(dt);

        // 2. Rapier 推进
        self.pipeline.step(
            self.gravity,
            &self.integration_parameters,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.upstream_soft_bodies,
            &mut self.ccd_solver,
            &(),
            &(),
        );
    }

    /// 显式积子路径：把轨道积分从 rapier 力律里抽出来，由 [`crate::integrator`]
    /// 按 `orbit_integration` 选定的辛积子推进 (translation, linvel)，rapier 仍
    /// 跑碰撞/约束/姿态。
    ///
    /// 与 `step_via_rapier_force` 同理：rapier 的 `pipeline.step` 末尾
    /// `advance_to_final_positions` 会用 solver 内部积分得到的 `next_position`
    /// **覆盖** `pos.position`，把显式积子写回的 translation 抹掉。为避免这种
    /// 窜改，本路径不调 `pipeline.step`，而是手写一个最小推进：
    ///   1. 显式积子把 translation/linvel 推进 dt（同步 `pos.next_position`）。
    ///   2. collider 跟随刚体位移更新（无 collider 时空跑）。
    ///   3. 姿态/角速度按 damping 单独积分（无外力矩时与 rapier writeback 等价）。
    ///
    /// 暂不处理碰撞/关节约束求解 —— 太空场景默认不插入 collider，约束为空；
    /// 若未来需要在此路径下处理对接约束，应在此处插入一次 velocity-only 的
    /// 约束求解，避免 advance_to_final_positions 把显式位置覆盖。
    fn step_via_explicit(&mut self, dt: f64) {
        // 自适应子步（`adaptive_substeps=true`）：以中心天体近心点引力放大为
        // 误差代理。文档承诺（CosmosWorldConfig 文档 + cosmos.h）"近心点
        // r < 2·r_eq 时按 adaptive_step_size × tolerance 动态加密子步"。此前
        // 字段只存不读，是死配置——现在按如下模型接线：
        //
        //   err ≈ base_err · (2·r_eq / r)²   （r < 2·r_eq 段的引力平方放大，
        //   base_err 是该积子的每步能量误差量级，与文档数字同源）
        //
        //   scale = adaptive_step_size(dt, err, tolerance, order) / dt
        //   substeps = ceil(verlet_substeps · scale)，上限 64（防误差代理在
        //   r → 0 时把子步数推到不可行），下限 verlet_substeps。
        //
        // 无中心天体或 r ≥ 2·r_eq（远心点）时与原行为完全一致（scale=1 →
        // substeps = verlet_substeps），近圆轨道零额外开销。
        let substeps = if self.adaptive_substeps {
            self.adaptive_substep_count(dt)
        } else {
            self.verlet_substeps.max(1) as usize
        };
        let sub_dt = dt / substeps as f64;

        for _ in 0..substeps {
            self.explicit_substep(sub_dt);
        }

        self.sync_colliders_after_verlet();
    }

    /// 自适应子步数：近心点加密的误差代理模型（见 `step_via_explicit` 注释）。
    /// 返回值恒 ≥ `verlet_substeps`、≤ 64。
    /// pub（A2）：收敛性测试/evidence 需要观测「给定 tolerance 会产生
    /// 多少子步」，宿主诊断同理；不改行为。
    pub fn adaptive_substep_count(&self, dt: f64) -> usize {
        const MAX_ADAPTIVE_SUBSTEPS: usize = 64;
        let base = self.verlet_substeps.max(1) as usize;
        let Some(central) = self.central_body else {
            return base;
        };
        // 取全体动态体中最小的中心距（近心点由最近的体决定）。
        let r_eq = central.equatorial_radius;
        if r_eq <= 0.0 || !r_eq.is_finite() {
            return base;
        }
        let mut r_min = f64::INFINITY;
        for (_, b) in self.bodies.iter() {
            if !b.is_dynamic() {
                continue;
            }
            let r = b.translation().length();
            if r < r_min {
                r_min = r;
            }
        }
        if !r_min.is_finite() || r_min >= 2.0 * r_eq {
            return base; // 远心点/无动态体：不加密
        }
        // 每步能量误差量级（与 `OrbitIntegration` 文档的数字同源）+ 阶数。
        let (base_err, order) = match self.orbit_integration {
            OrbitIntegration::Verlet => (1e-10, 2),
            OrbitIntegration::Yoshida4 | OrbitIntegration::Yoshida4Kahan => (1e-14, 4),
            OrbitIntegration::ForestRuth8 | OrbitIntegration::ForestRuth8Kahan => (1e-16, 8),
            OrbitIntegration::RapierForce => return base, // 不走显式路径
        };
        // 近心点引力放大：误差随 (r_eq/r)² 增长（r ≥ r_eq 段近似；r < r_eq 已在
        // 天体内部，`celestial_acceleration` 自会截断，这里只关心 2·r_eq ≥ r > 0）。
        let err = base_err * (2.0 * r_eq / r_min).powi(2);
        let tolerance = if self.adaptive_tolerance > 0.0 && self.adaptive_tolerance.is_finite() {
            self.adaptive_tolerance
        } else {
            return base;
        };
        let dt_next = mps_formula::integrators::adaptive_step_size(dt, err, tolerance, order);
        // 控制器给出的是「想要的整步 dt」。要 dt_next < dt（误差超容忍）时，
        // 用切分实现：substeps = base / scale（scale<1 → 子步变多）；scale>1
        // 不放大（整步已经满足容忍，切多只是浪费）。之前直接用 scale 乘
        // base，误差超容忍时 scale<1 反而把子步压回 base——加密失效。
        let scale = if dt > 0.0 { dt_next / dt } else { 1.0 };
        let scaled = if scale < 1.0 {
            (base as f64 / scale).ceil() as usize
        } else {
            base
        };
        scaled.clamp(base, MAX_ADAPTIVE_SUBSTEPS)
    }

    /// Verlet 路径结束后的 collider 同步：
    /// rapier 的 `ColliderSet` 不会在没跑 pipeline 时自动跟随刚体。
    /// 对"挂在刚体上"的 collider（`parent` 非空），其 world 位姿 =
    /// `parent_body.position * pos_wrt_parent`；这里按这条链路重算写回。
    fn sync_colliders_after_verlet(&mut self) {
        // P1.7: 跨步复用 `scratch_collider_updates` 缓冲，避免 `Vec::new()` + `collect()`
        // 每步堆分配。element 是 `(collider_handle, world_pose)`，后续一次性写回。
        self.scratch_collider_updates.clear();
        // 先快照 (collider_handle, parent_handle, offset)，再写回，避开同时借用。
        for (h, co) in self.colliders.iter() {
            if let Some(ph) = co.parent()
                && let Some(b) = self.bodies.get(ph)
            {
                let offset = co.position_wrt_parent().copied();
                let world = b.position() * offset.unwrap_or_default();
                self.scratch_collider_updates.push((h, world));
            }
        }
        for (handle, world) in self.scratch_collider_updates.drain(..) {
            if let Some(co) = self.colliders.get_mut(handle) {
                co.set_position(world);
            }
        }
    }

    /// 一次显式积子子步：按 `orbit_integration` 选定积子对所有动态刚体推进 dt。
    fn explicit_substep(&mut self, dt: f64) {
        // H. 阶段耗时剖分（env-gated，默认零开销）。
        // 仅当环境变量 `COSMOS_PROFILE=1` 时启用；每子步把 4 段耗时累加进
        // thread_local 累加器，并在 `explicit_substep` 首次调用打印表头。
        // 不设该变量时整段被 `if` 短路，编译器完全剥离，不影响任何数值/语义
        // （守「原方法不变」）。
        macro_rules! profile_phase {
            ($name:expr, $body:block) => {{
                // OnceLock 缓存 env 判定：`std::env::var` 每次调用都有分配 +
                // 系统调用开销，而 `COSMOS_PROFILE` 在进程生命周期内不变。
                // 首次评估后热路径只剩一次原子 load。
                static PROFILE_ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
                if *PROFILE_ENABLED
                    .get_or_init(|| std::env::var("COSMOS_PROFILE").as_deref() == Ok("1"))
                {
                    let _t0 = std::time::Instant::now();
                    let _r = $body;
                    crate::__cosmos_profile_record($name, _t0.elapsed());
                    _r
                } else {
                    $body
                }
            }};
        }

        // 1. 收集动态体快照 (handle, pos, vel, mass) 到复用缓冲 +
        //    填充每体 perturbation。P0.2: 与 `apply_forces` 共用一段热路径，
        //    避免同步漂移到两份独立实现（曾因此 mps-cosmos 计算出的引力
        //    和显式积子读到的引力不一致）。
        profile_phase!("collect", {
            self.collect_dynamic_tasks();
        });

        // 2. n-body 源质心位置 + 姿态快照写入复用缓冲（按 arena index O(1) 查）。
        profile_phase!("refresh", {
            self.refresh_n_body_sources();
        });

        // 3. 构造本子步共享的 AccelContext（含相对论修正分支开关）。
        let ctx = crate::integrator::AccelContext {
            celestials: &self.celestials,
            n_body_sources: &self.n_body_sources,
            source_positions: &self.scratch_source_positions,
            source_rotations: &self.scratch_source_rotations,
            source_pos_gm: self.scratch_source_pos_gm.as_slice(),
            softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            sun_position: self.sun_position,
            relativistic: self.relativistic_correction,
            has_irregular_sources: self.has_irregular_sources,
            nb_parallel: crate::integrator::nb_parallel_for_workload(
                self.scratch_tasks.len(),
                self.n_body_sources.len(),
            ),
            ff_simd: crate::integrator::ff_simd_enabled(),
            // 根帧探针（非带帧体）：不带帧，`frame_origin` 为零 → `lift` 恒等，
            // 与改动前逐位一致。带帧体走 `advance_framed_bodies` 的独立分支。
            frame_origin: Offset::ZERO,
            frame_angular_velocity: Vector::ZERO,
            // 根帧探针不需要预定位表：源本来就是根帧坐标，减法直接成立。
            celestial_positions: None,
        };

        // 3.5 并行预计算每体的初始加速度 `a0 = total_acceleration(pos, vel, ...)`。
        // 每个体的 a0 只读冻结快照 `ctx` + 自身 (pos,vel,mass,handle,pert) 标量，
        // **不读任何其它体的可变状态**——故按体并行求值与串行逐位一致（不加、不
        // 减、不重排任何浮点运算顺序）。这是 n-body 互引力 O(N·M) 最贵的一次
        // 评估（Verlet 每体恰好一次；高阶积子内部还会在偏移位置上重估，但首评
        // 即 a0，后续在并行预计算之外按原顺序串行，数值不变）。单线程下
        // `par_iter` 退化为顺序，无额外开销；多体场景由 rayon 自动分到多核。
        // `mode` 须在并行块前定下来（闭包里要用它决定走哪条积子 + 是否跳过 ho）。
        let mode = self.orbit_integration;
        let n_tasks = self.scratch_tasks.len();
        // 3.5 并行预计算每体的「初始加速度」与「高阶推进」(+ Kahan 推进)。
        // 每个体的求值都只依赖冻结快照 `ctx` + 自身 (pos,vel,mass,handle,pert)
        // 标量（+ Kahan 累加态的**拷贝**），**不读任何其它体的可变状态**——
        // 故按体并行求值与串行逐位一致（不加、不减、不重排任何浮点运算顺序）。
        // n-body 互引力 O(N·M) 最贵的评估（Verlet 的 a0、高阶积子的首评 + 偏移
        // 位置重估）都在这里并行完成；单线程下 `par_iter` 退化为顺序、无额外
        // 开销，多体场景由 rayon 自动分到多核。串行循环只做「预计算结果写回
        // body / Kahan 态」。Kahan 模式的 per-body 累加态：首次出现按 body 当前
        // pos/vel 初始化，之后每步由并行 advance 产出新态写回（见 3.5 + 写回段）。
        // 先确保 `kahan_state` 足够长且本 task 槽已初始化，再把累加态拷出到
        // `self.kahan_src_buf`（跨子步复用缓冲，纯 Copy），供并行 advance 使用。
        // 复用而非每子步新建：稳态零堆分配。
        //
        // 索引约定：`kahan_src_buf` 按 **task 序号**（`scratch_tasks` 的下标）
        // 填充/读取——`scratch_tasks` 只含动态体，而 rapier 槽 id（`into_raw_parts().0`）
        // 含 fixed 体留下的空洞，二者不可混用。此前并行 advance 用槽 id 索引本
        // 缓冲，fixed 体存在时会读到别的体的 Kahan 累加态（数值错误），槽 id
        // ≥ n_tasks 时直接越界 panic（P1 回归，见 mps-test `cosmos/world.rs`
        // `kahan_src_buf_is_indexed_by_task_position_with_fixed_bodies`）。
        self.kahan_src_buf.clear();
        self.kahan_src_buf.reserve(n_tasks);
        for &(h, p, v, _m, _pt) in &self.scratch_tasks {
            let idx = h.into_raw_parts().0 as usize;
            if idx >= self.kahan_state.len() {
                self.kahan_state.resize(idx + 1, None);
            }
            let need_kahan = matches!(
                mode,
                OrbitIntegration::Yoshida4Kahan | OrbitIntegration::ForestRuth8Kahan
            );
            if need_kahan && self.kahan_state[idx].is_none() {
                self.kahan_state[idx] = Some((
                    mps_formula::math::KahanVec3::new(crate::integrator::ffi_vec3_pub(p)),
                    mps_formula::math::KahanVec3::new(crate::integrator::ffi_vec3_pub(v)),
                ));
            }
            self.kahan_src_buf
                .push(self.kahan_state.get(idx).and_then(|s| *s));
        }
        // 复用 `self.advance_buf`：先 `clear()`（保留容量），再用 `par_extend`
        // 原地追加预计算结果，避免每子步 `Vec::with_capacity` + `collect()` 的
        // 堆分配。rayon `unzip` 仅支持 2 元组，这里手动收成 3 元组 vec。
        self.advance_buf.clear();
        profile_phase!("advance", {
            if n_tasks > 0 {
                self.scratch_tasks
                    .par_iter()
                    .with_min_len(16)
                    // 按 task 序号枚举：`kahan_src_buf` 与 `scratch_tasks` 同序
                    // （见上方填充段），故第 i 个 task 读 `kahan_src_buf[i]`。
                    // 全动态稠密 id 时 task 序号 == rapier 槽 id，与旧行为
                    // 逐位一致；有 fixed 体/空洞时槽 id 不再是合法下标。
                    .enumerate()
                    .map(|(i, &(h, pos, vel, mass, perturb))| {
                        let a0 = crate::integrator::total_acceleration(
                            Position::from_vector(pos),
                            vel,
                            mass,
                            h,
                            &ctx,
                            perturb.as_ref(),
                        );
                        // Verlet 模式只用到 a0；高阶/Kahan 推进按需计算，避免冗余的
                        // 额外 `total_acceleration` 评估（与 a0 同输入，纯浪费）。
                        let (ho, kaho) = if matches!(mode, OrbitIntegration::Verlet) {
                            (None, None)
                        } else {
                            // 高阶推进纯函数：冻结 v0、只评估快照上加速度，与串行
                            // 内联调用逐位一致。
                            let ho = crate::integrator::advance_highorder(
                                mode, pos, vel, mass, h, perturb, &ctx, dt,
                            );
                            // Kahan 推进纯函数：用拷贝出来的累加态，跨步补偿不重置，
                            // 与串行 `explicit_highorder_kahan_step` 逐位一致。
                            // 下标用 task 序号 i（不是槽 id）：`kahan_src_buf[i]`。
                            let kaho = self.kahan_src_buf[i].map(|(kp, kv)| {
                                crate::integrator::advance_highorder_kahan(
                                    mode, pos, vel, kp, kv, mass, h, perturb, &ctx, dt,
                                )
                            });
                            (Some(ho), kaho)
                        };
                        (a0, ho, kaho)
                    })
                    .collect_into_vec(&mut self.advance_buf);
            }
        });
        // B2: 写回循环并行化。拆开 `self` 的多个可变字段，对 `scratch_tasks` 做
        // `par_iter` 并发写回 body / Kahan 态。
        //
        // 安全性（why unsafe 是 sound 的）：每个 task 对应一个唯一动态刚体
        // `handle`，`bodies.get_mut(handle)` 只写该体；`kahan_idx` 由 handle 派生，
        // `kahan_state[kahan_idx]` 是该体独占的累加态槽。两个可变字段的写入槽在
        // 不同 task 之间**完全不重叠**，故并发写回无数据竞争、无别名——与串行
        // **逐位一致**（每体终态只取决于自身预计算结果，跨体写回顺序无关）。
        // rayon 的 `for_each` 要求 `Fn`，无法在闭包内对捕获的 `&mut` 字段做每调用
        // 重借用；这里用裸指针把「互不重叠的可变借用」显式化，等价于「每体一把锁」
        // 但零开销。kahan_state 已在 3.5 段按最大 idx 预扩容，此处直接赋值（并发
        // resize 才是数据竞争，已规避）。`&ctx` / `advance_buf` / `scratch_tasks` /
        // `arena_cmd_forces` 皆为共享只读。
        profile_phase!("writeback", {
            {
                let CosmosWorld {
                    bodies,
                    kahan_state,
                    arena_cmd_forces,
                    scratch_tasks,
                    advance_buf,
                    ..
                } = self;
                // 把两个可变字段降级为裸指针地址（usize，可 `Send`/`Sync`），在闭包内
                // 按需重借为 `&mut`。槽不重叠，故并发解引用写不同内存是安全的。
                let bodies_addr = bodies as *mut rapier3d::dynamics::RigidBodySet as usize;
                let kahan_addr = kahan_state
                    as *mut Vec<
                        Option<(mps_formula::math::KahanVec3, mps_formula::math::KahanVec3)>,
                    > as usize;
                scratch_tasks
                    .par_iter()
                    .enumerate()
                    .with_min_len(16)
                    .for_each(|(i, &(handle, _pos, _vel, mass, perturbation))| {
                        // SAFETY: 见上。`bodies_addr`/`kahan_addr` 是 `self` 字段的地址，
                        // 本闭包运行期间 `self` 不被其它地方借用；每个 task 写唯一槽。
                        let bodies =
                            unsafe { &mut *(bodies_addr as *mut rapier3d::dynamics::RigidBodySet) };
                        let kahan_state = unsafe {
                            &mut *(kahan_addr
                                as *mut Vec<
                                    Option<(
                                        mps_formula::math::KahanVec3,
                                        mps_formula::math::KahanVec3,
                                    )>,
                                >)
                        };
                        let kahan_idx = handle.into_raw_parts().0 as usize;
                        // 高阶/Kahan 推进已并行预计算（见 3.5），直接取用，避免串行
                        // 重复求值。
                        let (a0, ho, kahan) = &advance_buf[i];

                        let body = match bodies.get_mut(handle) {
                            Some(b) => b,
                            None => return,
                        };

                        match mode {
                            OrbitIntegration::Verlet => {
                                let a0 = *a0;
                                crate::integrator::verlet_step(
                                    body,
                                    a0,
                                    &ctx,
                                    mass,
                                    handle,
                                    perturbation,
                                    dt,
                                );
                            }
                            OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8 => {
                                #[allow(clippy::clone_on_copy)]
                                let (r1, v1) = ho.expect("ho 预计算应已就绪").clone();
                                body.set_translation(r1, false);
                                body.set_linvel(v1, false);
                            }
                            OrbitIntegration::Yoshida4Kahan
                            | OrbitIntegration::ForestRuth8Kahan => {
                                #[allow(clippy::clone_on_copy)]
                                let (r1, v1, kp, kv) = kahan.expect("kahan 预计算应已就绪").clone();
                                // 把并行 advance 产出的新 Kahan 态写回 world 缓存。
                                kahan_state[kahan_idx] = Some((kp, kv));
                                body.set_translation(r1, false);
                                body.set_linvel(v1, false);
                            }
                            OrbitIntegration::RapierForce => {
                                unreachable!("RapierForce 不走显式路径")
                            }
                        }

                        // 命令环注入的合力（AddForce，显式路径）：在积子推进之上叠加一个
                        // 常加速度半隐式欧拉修正（F 在本子步视为常量，与积子同阶精度）。
                        // 不改动 `integrator` 签名即可让 arena 命令力在所有显式积子模式下生效。
                        if mass > 0.0 {
                            let f = arena_cmd_forces.get(kahan_idx).copied().flatten();
                            if let Some(f) = f {
                                let a_cmd = f / mass;
                                let dv = a_cmd * dt;
                                let v_now = body.linvel();
                                body.set_linvel(v_now + dv, false);
                                let r_now = body.translation();
                                body.set_translation(r_now + a_cmd * (0.5 * dt * dt), false);
                            }
                        }
                    });
            }
        });

        // 4. 帧作用域体：用**帧内权威坐标**推进（ADR-0050）。
        //    这一步必须在上面的整段之后：上面用的是根帧缓存视图，两批体互不重叠
        //    （`collect_dynamic_tasks` 已排除带帧体）。
        self.advance_framed_bodies(dt);
        // 5. 转动帧的姿态前进（ADR-0051）：与刚体走同一条时间线，重演复现 dt
        //    序列即可逐位对齐。静止帧无操作。
        self.frames.graph_mut().advance_rotations(dt);
    }

    /// 推进所有带帧体一步（[ADR-0050](../../../docs/adr/0050-frame-scoped-bodies.md)）。
    ///
    /// 与根帧路径的差别只在**坐标从哪儿来**：这里用 `FrameScope` 里的帧内权威
    /// 坐标，力律入口把探针抬回根帧（`AccelContext::frame_origin`），算出的加速度
    /// 再用回帧内——平移不改变位移向量，所以这一步是精确的，不是近似。
    ///
    /// 结果写两个地方：
    /// 1. 帧内坐标/速度（权威值，`FrameScope`）；
    /// 2. `translation`/`linvel`（根帧缓存视图，arena / 查询 / 宿主读的）。
    ///
    /// `frames.is_active() == false` 时整段短路，不改任何数值。
    fn advance_framed_bodies(&mut self, dt: f64) {
        if !self.frames.is_active() {
            return;
        }
        let mode = self.orbit_integration;
        // 只支持「不用 Kahan 累加态」的三种模式（`assign_frame` 在登记时就已拒绝
        // 其余模式，这里再兜一次：模式不支持就静默不动，而不是拿根帧坐标凑数）。
        let supported = matches!(
            mode,
            OrbitIntegration::Verlet | OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8
        );
        if !supported {
            return;
        }

        let handles: Vec<_> = self.frames.framed_handles().to_vec();
        if handles.is_empty() {
            return;
        }

        // 第一段：只读快照 → 算出每体的新帧内坐标/速度。不写任何东西。
        let mut updates: Vec<(RigidBodyHandle, FrameId, Position, Vector)> =
            Vec::with_capacity(handles.len());
        for h in handles {
            let Some(state) = self.frames.state(h) else {
                continue;
            };
            if !self.bodies.get(h).is_some_and(|b| b.is_dynamic()) {
                continue;
            }
            // 帧不存在/非有限时跳过，而不是用错坐标算。
            if self.frames.graph().origin_in_root(state.frame).is_err() {
                continue;
            }
            // 转动帧的角速度（ADR-0051）：伪力在积分器里叠加。
            let omega = self
                .frames
                .graph()
                .frame(state.frame)
                .map(|f| f.angular_velocity())
                .unwrap_or(Vector::ZERO);
            let mass = self.bodies.get(h).map_or(0.0, |b| b.mass());
            let perturbation = self.perturbation_for(h).copied();
            // 到这里所有对 `self` 的只读借用都结束了，可以按探针帧重建视图。
            //
            // **一次把四张表都定位好**（天体源 / n-body 位置 / n-body SOA / 太阳），
            // 于是 `frame_origin` 可以是零：源已经在本帧坐标里，再减一次就成了
            // 双重定位（`1e26` 量级上直接错两个量级）。
            self.prepare_frame_view(state.frame);
            let ctx = crate::integrator::AccelContext {
                celestials: &self.celestials,
                n_body_sources: &self.n_body_sources,
                source_positions: &self.scratch_source_positions_local,
                source_rotations: &self.scratch_source_rotations,
                source_pos_gm: self.scratch_source_pos_gm_local.as_slice(),
                softening_sq: self.n_body_softening_sq,
                central_body: self.central_body,
                sun_position: self.scratch_sun_local,
                relativistic: self.relativistic_correction,
                has_irregular_sources: self.has_irregular_sources,
                nb_parallel: crate::integrator::nb_parallel_for_workload(
                    1,
                    self.n_body_sources.len(),
                ),
                ff_simd: crate::integrator::ff_simd_enabled(),
                // 源已在本帧坐标里（见上），这里必须是零。
                frame_origin: Offset::ZERO,
                frame_angular_velocity: omega,
                celestial_positions: Some(&self.scratch_celestial_local),
            };
            let a0 = crate::integrator::total_acceleration(
                state.position,
                state.velocity,
                mass,
                h,
                &ctx,
                perturbation.as_ref(),
            );
            let (r1, v1) = match mode {
                OrbitIntegration::Verlet => crate::integrator::verlet_advance(
                    state.position,
                    state.velocity,
                    a0,
                    mass,
                    h,
                    &ctx,
                    perturbation.as_ref(),
                    dt,
                ),
                OrbitIntegration::Yoshida4 | OrbitIntegration::ForestRuth8 => {
                    let (r, v) = crate::integrator::advance_highorder(
                        mode,
                        state.position.to_vector(),
                        state.velocity,
                        mass,
                        h,
                        perturbation,
                        &ctx,
                        dt,
                    );
                    (Position::from_vector(r), v)
                }
                OrbitIntegration::Yoshida4Kahan | OrbitIntegration::ForestRuth8Kahan => {
                    unreachable!("assign_frame 已拒绝 *Kahan 模式")
                }
                OrbitIntegration::RapierForce => unreachable!("assign_frame 已拒绝 RapierForce"),
            };
            updates.push((h, state.frame, r1, v1));
        }

        // 第二段：写回。帧内坐标是权威值；`translation`/`linvel` 是它的根帧投影。
        //
        // 转动帧（ADR-0051）下速度必须换成根帧速度 `v_root = v_frame + ω×r_frame`：
        // 否则 arena 回读与宿主查询会看到「帧内动、世界不动」，诊断全错。位姿只要
        // 位置，所以 `translation` 不受这一项影响。
        for (h, _frame, r1, v1) in updates {
            self.frames.set_local_position(h, r1);
            self.frames.set_velocity(h, v1);
            let Some(state) = self.frames.state(h) else {
                continue;
            };
            let Ok(root) = self.frames.root_position(h, state) else {
                continue;
            };
            let v_root = self.frames.root_velocity(state);
            if let Some(b) = self.bodies.get_mut(h) {
                b.set_translation(root.to_vector(), false);
                b.set_linvel(v_root, false);
            }
        }
    }

    /// 收集动态刚体快照 `(handle, pos, vel, mass, perturbation)` 到
    /// `scratch_tasks`（跨帧复用，避免 `vec!` 分配）。同时用 arena index 把
    /// 对应的 `perturbations` 配置就地写回 `task.4`，规避同时 mut 借用
    /// `self.scratch_tasks` 和 immut 借用 `self.perturbations` 的冲突。
    ///
    /// 被 [`Self::explicit_substep`] (Verlet 积子) 和 [`Self::apply_forces`]
    /// (RapierForce 路径) 共用。
    ///
    /// **§1 优化（消除每子步 Vec 重新分配）**：原实现每子步 `self.scratch_tasks =
    /// collected` 把复用缓冲重新赋值成一个全新 `Vec`，导致每帧每子步 2 次堆分配 +
    /// 1 次 drop，直接破坏 A1/A2「稳态零堆分配」目标。现改为：
    /// - `scratch_handles` 复用缓冲 `clear()` + `par_extend` 收集动态体 handle；
    /// - `scratch_tasks` 复用缓冲 `clear()`（保留容量）+ `par_extend` 原地追加快照，
    ///   不再新建临时 `Vec`、不再重新赋值。稳态下两缓冲容量随工作集收敛后零分配。
    fn collect_dynamic_tasks(&mut self) {
        self.scratch_handles.clear();
        // 动态体数量在首帧工作集化时收敛，后续帧不再增长；先 reserve 避免零散
        // push 触发的 incremental grow。
        let n_dynamic_hint = self.bodies.len();
        self.scratch_handles.reserve(n_dynamic_hint);
        self.scratch_tasks.clear();
        self.scratch_tasks.reserve(n_dynamic_hint);
        // B1: 每体只读快照写入各自槽。先串行收集动态体 handle（廉价，
        // `RigidBodySet::iter` 可用），再 `par_extend` 过 handle 并行取 translation/
        // linvel/mass 快照（读 `bodies.get` 为 `&self` 共享读，`RigidBodySet` 是
        // `Sync`，跨线程安全）—— 真正耗时的快照并行化。顺序由 handle 收集保序，
        // 每个体只写自己的槽、无别名，与串行逐位一致（内容完全相同，仅求值并发）。
        // 复用 `scratch_handles`：每子步 `clear()` + `extend`（std 迭代器复用容量，
        // 仅在容量不足时增长，不做每子步新建 Vec）。
        self.scratch_handles.extend(
            self.bodies
                .iter()
                .filter(|(_, b)| b.is_dynamic())
                // 帧作用域（ADR-0050）：带帧体的权威坐标在 `self.frames` 里，
                // 由 `advance_framed_bodies` 单独推进；这里必须排除，否则同一个
                // 体会被积两遍（一遍用根帧缓存视图、一遍用帧内坐标）。
                // 不带帧时 `is_framed` 恒 false，与改动前逐位一致。
                .filter(|(h, _)| !self.frames.is_framed(*h))
                .map(|(h, _)| h),
        );
        // 复用 `scratch_tasks`：原地 `par_extend`（rayon 并行迭代器），不新建临时
        // Vec、不重新赋值。
        self.scratch_tasks
            .par_extend(self.scratch_handles.par_iter().map(|&h| {
                let b = self.bodies.get(h).expect("handle 来自 bodies.iter，必存在");
                (h, b.translation(), b.linvel(), b.mass(), None)
            }));
        // 填充每体 perturbation（Copy）。先单独线性扫一遍 perturbations（与
        // scratch_tasks 按 arena index 对齐），再就地写回 task.4，规避
        // "在 iter_mut 借用内同时不可变借 self.perturbations" 的借用冲突。
        for task in self.scratch_tasks.iter_mut() {
            let idx = task.0.into_raw_parts().0 as usize;
            let p = self
                .perturbations
                .get(idx)
                .and_then(|c| c.as_ref())
                .copied();
            task.4 = p;
        }
    }

    /// n-body 源质心位置 + 姿态快照写入复用缓冲（按 arena index O(1) 查）。
    /// 同时按 `body.mass()` 重算每源的 `gm`，并对不规则源按比例缩放每个
    /// `MassPoint.gm`（保持几何结构不变，仅质量跟随刚体走）。
    ///
    /// 被 [`Self::explicit_substep`] (Verlet 积子) 和 [`Self::apply_forces`]
    /// (RapierForce 路径) 共用 —— P0.2: 原先两处分别内联，曾出现单边更新
    /// 漂移（explore_substep 已内联版本会跳过空源 fast-path 但 apply_forces
    /// 旧版本仍用空源 `gm=0` 分支，导致 RapierForce 路径下新加入的源 gm 不
    /// 跟随质量变化，引力数值与显式积子错位）。
    fn refresh_n_body_sources(&mut self) {
        // P2.15: avoid the previous `clear() + resize(n, ZERO/IDENTITY)` which
        // zeroed the entire buffer every frame. We instead:
        //   1. `truncate(buf_len)` — drops the tail when the arena shrank
        //      (drop happens in-place, no alloc; remaining slots retain last
        //      frame's values which are about to be overwritten below).
        //   2. `resize_with(buf_len, default)` — grows only when the arena
        //      grew (zeroes just the *new* tail, not the whole buffer).
        //   3. The `idx < scratch.len()` guard at the write site already covers
        //      removed-source slots — those slots keep their old value but the
        //      source's `gm` was just set to 0 in this same iteration, so the
        //      stale position data is never read (downstream `celestial_*` /
        //      `n_body_*` multiply by `gm`).
        // `buf_len` is the arena *slot extent* (max slot index + 1, see
        // `arena_slot_extent`), NOT `bodies.len()`: `Arena::remove` leaves a
        // tombstone, so after any removal a surviving body's slot index can be
        // >= `len()`, and the hot path reads these buffers with
        // `get_unchecked(src_idx)` — sizing to `len()` would be an OOB read.
        let buf_len = crate::integrator::arena_slot_extent(&self.bodies);
        // Sized by arena *capacity* (max slot + 1), not occupied `len()`: after a
        // body removal a surviving slot index can be >= `len()`, and the hot path
        // below reads these buffers with `get_unchecked(src_idx)`.
        self.scratch_source_positions.truncate(buf_len);
        if self.scratch_source_positions.len() < buf_len {
            self.scratch_source_positions
                .resize_with(buf_len, || Vector::ZERO);
        }
        self.scratch_source_rotations.truncate(buf_len);
        if self.scratch_source_rotations.len() < buf_len {
            self.scratch_source_rotations
                .resize_with(buf_len, || Rotation::IDENTITY);
        }
        // B1: 源之间完全独立（各写自己 idx 槽、只读 bodies）。拆成两段并行：
        //   Pass 1 —— `par_iter_mut` 刷新每个源的 `gm` 与 `points` 缩放（拆开
        //     `self` 可变借用：`bodies` 只读 + `n_body_sources` 可写，互不 alias）。
        //   Pass 2 —— 并行读每个源刚体的 translation/rotation，收集 `(idx,pos,rot)`，
        //     再串行写回 `scratch_source_*`（idx 唯一、写回廉价，与串行逐位一致）。
        {
            let CosmosWorld {
                bodies,
                n_body_sources,
                ..
            } = self;
            n_body_sources.par_iter_mut().for_each(|s| {
                let Some(b) = bodies.get(s.handle) else {
                    // 源刚体已移除：清零引力参数（含质点 gm），位置/姿态保持占位
                    s.gm = 0.0;
                    for mp in &mut s.points {
                        mp.gm = 0.0;
                    }
                    return;
                };
                // fixed 刚体的 `mass()` 恒为 0（rapier 对被固定体的定义），若拿它覆盖注册时
                // 传进来的 gm，"固定体当引力源中心"（恒星）的引力会被清零 → 行星不受力不公转。
                // 因此只有刚体真的带质量时才刷新 gm，否则保留注册值。
                let mass = b.mass();
                if mass <= 0.0 {
                    return;
                }
                let new_gm = gm_from_mass(mass);
                // 不规则源：按新质量/原 gm 比例缩放每个 MassPoint.gm（保持几何结构
                // 不变、只是质量跟着刚体走）。
                if !s.points.is_empty() && s.gm > 0.0 {
                    let scale = new_gm / s.gm;
                    if (scale - 1.0).abs() > 1e-12 {
                        for mp in &mut s.points {
                            mp.gm *= scale;
                        }
                    }
                }
                s.gm = new_gm;
            });
        }
        // Pass 2: 并行取每个源刚体的 world 位姿，串行写回各自 idx 槽；同时攒
        // SOA 表 `scratch_source_pos_gm`（与 `n_body_sources` 同序），供全 monopole
        // 热路径只读一张连续表（缓存局部性更好）。idx 唯一、写回廉价。
        self.scratch_source_pos_gm.clear();
        self.scratch_source_pos_gm
            .reserve(self.n_body_sources.len());
        let snaps: Vec<(usize, Vector, Rotation, f64)> = self
            .n_body_sources
            .par_iter()
            .map(|s| {
                let idx = s.handle.into_raw_parts().0 as usize;
                match self.bodies.get(s.handle) {
                    // 已移除源（gm 已置 0）：占位零位姿；下游乘 gm=0 不读，等价。
                    None => (idx, Vector::ZERO, Rotation::IDENTITY, 0.0),
                    Some(b) => (idx, b.translation(), *b.rotation(), s.gm),
                }
            })
            .collect();
        for (idx, p, r, gm) in snaps {
            if idx < self.scratch_source_positions.len() {
                self.scratch_source_positions[idx] = p;
                self.scratch_source_rotations[idx] = r;
            }
            self.scratch_source_pos_gm.push((p, gm));
        }
        // 聚合「是否存在不规则质量分布源」：带 `points` 且 `near_field_threshold > 0`
        // 的源才计入。用于 `total_acceleration` 短路近场 O(P) 分支的整体判定
        // （数值惰性：false 时该分支本就不触发）。纯只读聚合，无额外分配。
        let has_irregular = self
            .n_body_sources
            .iter()
            .any(|s| !s.points.is_empty() && s.near_field_threshold() > 0.0 && s.gm > 0.0);
        self.has_irregular_sources = has_irregular;
    }

    /// 基于 `scratch_tasks` 已构建好的动态体列表 + `scratch_source_positions` /
    /// `scratch_source_rotations` 快照做一次 force 注入。调用方必须**先**调过
    /// [`Self::collect_dynamic_tasks`] 与 [`Self::refresh_n_body_sources`]，否则
    /// `scratch_tasks` 是空（首次）/ stale（与 body 数不同步）。
    ///
    /// 不重置 user_force —— 调用方负责先 reset_forces（rapier 不会自动清掉
    /// 上轮 `add_force` 累积量，见 rapier doc）。
    ///
    /// P1.12 / L3：原 `apply_forces` 的 force 注入主体；保留为独立方法以让
    /// `step_via_rapier_force` 在 reset_forces 与力注入之间插入"按 scratch_tasks
    /// 精准 reset dynamic bodies"步骤而无需重复 collect_dynamic_tasks。
    ///
    /// 多线程：逐体合力求值只读冻结快照（`scratch_tasks`、源位姿快照、
    /// `celestials` / `n_body_sources` / `central_body` / `sun_position`），写回
    /// 只落在本体的 force / torque 累加槽——按体并行（`with_min_len(16)`，与
    /// 显式路径的 advance / 写回段同款）与串行**逐位一致**：每体的计算序列一个
    /// 浮点运算都不变，跨体的 `add_force` 写入槽互不重叠、顺序无关。唯一需要
    /// 读 `bodies` 的潮汐自旋采样被提前到串行预备段（潮汐默认关闭，常见配置
    /// 下整段退化为一次 `any()` 判定）。
    fn inject_forces_from_collected_tasks(&mut self, dt: f64) {
        let n_tasks = self.scratch_tasks.len();
        if n_tasks == 0 {
            return;
        }

        // 潮汐（Hut 1981）需要每个体的角速度。并行阶段对 `bodies` 只做
        // `get_mut` 写回（裸指针模式，见下），不能与共享读并发——把「需要潮汐」
        // 配置下的 spin 采样提前到串行预备段。仅当存在 enable_tidal 扰动时才
        // 真正遍历 bodies；默认关闭 → 这里是一次 O(N) `any()` 判定。
        let need_tidal = self.central_body.is_some()
            && self.scratch_tasks.iter().any(|(_, _, _, _, pt)| {
                pt.as_ref()
                    .is_some_and(|c| c.enable_tidal && c.tidal_radius > 0.0)
            });
        let tidal_spins: Vec<Vector> = if need_tidal {
            self.scratch_tasks
                .iter()
                .map(|&(handle, _, _, _, _)| {
                    self.bodies
                        .get(handle)
                        .map(|b| {
                            let av = b.angvel();
                            Vector::new(av.x, av.y, av.z)
                        })
                        .unwrap_or(Vector::ZERO)
                })
                .collect()
        } else {
            Vec::new()
        };

        {
            let CosmosWorld {
                celestials,
                n_body_sources,
                scratch_source_positions,
                scratch_source_rotations,
                n_body_softening_sq,
                central_body,
                sun_position,
                bodies,
                scratch_tasks,
                ..
            } = self;
            // 只读字段降为共享引用 / Copy 标量（跨线程共享安全：显式路径的
            // advance 段已按同样形状把 `AccelContext` 共享给 rayon worker）。
            let celestials: &[crate::gravity::CelestialSource] = celestials;
            let n_body_sources: &[crate::gravity::NBodySource] = n_body_sources;
            let scratch_source_positions: &[Vector] = scratch_source_positions;
            let scratch_source_rotations: &[Rotation] = scratch_source_rotations;
            let softening_sq = *n_body_softening_sq;
            let sun_position = *sun_position;
            let central_body = *central_body;
            // 把唯一可变字段降级为裸指针地址（usize，可 `Send`/`Sync`），在闭包内
            // 按需重借为 `&mut`。槽不重叠，故并发解引用写不同内存是安全的。
            let bodies_addr = std::ptr::from_mut(&mut *bodies) as usize;
            scratch_tasks
                .par_iter()
                .enumerate()
                .with_min_len(16)
                .for_each(|(i, &(handle, pos, vel, mass, perturbation))| {
                    let mut total_force = Vector::ZERO;
                    // 本体的坐标只在这里降级一次；下面所有力律接收的是位移
                    // （ADR-0048 P0）。
                    let probe = Position::from_vector(pos);
                    // 潮汐自旋力矩累加（Hut 1981），在扰动块内计算、于下方与力一并施加。
                    let mut tidal_torque_vec = Vector::ZERO;

                    // 天体引力：加速度 × 质量。相对位移在这里形成（ADR-0048 P0），
                    // 力律本身只接收 `Offset`。
                    for src in celestials {
                        let accel = celestial_acceleration(src.offset_to(probe), src);
                        total_force += accel * mass;
                    }

                    // n-body 互引力：直接 slice 索引取源位置/姿态，跳过空源快路径与闭包虚调用。
                    // 不规则质量分布分支：近场（dist ≤ src.near_field_threshold()）且源带 points
                    // 时按 Σ G·mᵢ·dᵢ/|dᵢ|³ 求和，由源姿态把 local_offset 变到世界坐标——这是
                    // 非球星体方向性拉扯的物理路径。远场/无 points → 单 monopole。
                    if !n_body_sources.is_empty() {
                        let exclude = handle.into_raw_parts().0 as usize;
                        let mut acc_nb = Vector::ZERO;
                        // 与 `integrator::total_acceleration` 同款优化：源快照按 `bodies.len()`
                        // 建好、索引必在界内，用 `get_unchecked` 省掉每源每体的 `Option` +
                        // `unwrap_or` 分支；近场不规则分支（带 `points` 的源）从主 monopole
                        // 循环里摘出，主路径不再判 `!src.points.is_empty()`。
                        debug_assert!(scratch_source_positions.len() >= n_body_sources.len());
                        for src in n_body_sources {
                            let src_idx = src.handle.into_raw_parts().0 as usize;
                            if src_idx == exclude || src.gm <= 0.0 {
                                continue;
                            }
                            let r_j = unsafe { *scratch_source_positions.get_unchecked(src_idx) };
                            let d = Offset::between(Position::from_vector(r_j), probe);
                            let dist_sq = d.length_squared() + softening_sq;
                            if dist_sq < 1.0 {
                                continue;
                            }
                            let dist = dist_sq.sqrt();
                            let near_threshold = src.near_field_threshold();
                            if !src.points.is_empty()
                                && near_threshold > 0.0
                                && dist <= near_threshold
                            {
                                let rot =
                                    unsafe { *scratch_source_rotations.get_unchecked(src_idx) };
                                for mp in &src.points {
                                    if mp.gm <= 0.0 {
                                        continue;
                                    }
                                    let world = Position::from_vector(r_j)
                                        + Offset::rotated(mp.local_offset, rot);
                                    let d_i = Offset::between(world, probe);
                                    let dist_sq_i = d_i.length_squared() + softening_sq;
                                    if dist_sq_i < 1.0 {
                                        continue;
                                    }
                                    let dist_i = dist_sq_i.sqrt();
                                    acc_nb += d_i.to_vector() * (mp.gm / (dist_sq_i * dist_i));
                                }
                            } else {
                                acc_nb += d.to_vector() * (src.gm / (dist_sq * dist));
                            }
                        }
                        total_force += acc_nb * mass;
                    }

                    // 环境扰动
                    if let Some(cfg) = perturbation {
                        if cfg.enable_drag
                            && let Some(central) = central_body
                        {
                            let altitude = pos.length() - central.equatorial_radius;
                            let density =
                                crate::perturbation::atmosphere_density_at(central, altitude);
                            if density > 0.0 {
                                let atmosphere_vel = angular_velocity_of(central).cross3(pos);
                                if let Some(f) = atmospheric_drag_force(
                                    vel,
                                    atmosphere_vel,
                                    density,
                                    cfg.drag_coefficient,
                                    cfg.area,
                                    mass,
                                ) {
                                    total_force += f;
                                }
                            }
                        }
                        if cfg.enable_solar && cfg.optical_area > 0.0 {
                            let sun_to_body = pos - sun_position;
                            let r = sun_to_body.length();
                            let sun_dir = if r > 1e-9 {
                                -sun_to_body / r
                            } else {
                                Vector::ZERO
                            };
                            let mut f = solar_pressure_force(
                                sun_to_body,
                                sun_dir,
                                cfg.optical_area,
                                cfg.reflectivity,
                                AU,
                            );
                            // 日食（阴影锥）衰减：仅当显式开启且设有 center_body 时生效，
                            // 默认关闭 → 不影响现有光压输出（原方法不变）。
                            if cfg.enable_eclipse
                                && let Some(central) = central_body
                                && central.equatorial_radius > 0.0
                            {
                                let att = crate::perturbation::eclipse_attenuation(
                                    pos,
                                    sun_position,
                                    central.equatorial_radius,
                                    mps_formula::celestial_data::SUN_EQ_RADIUS,
                                );
                                f *= att;
                            }
                            total_force += f;
                        }
                        // 太阳风动压：沿用与光压相同的「太阳→物体」几何方向。
                        if cfg.enable_solar_wind && cfg.solar_wind_area > 0.0 {
                            let sun_to_body = pos - sun_position;
                            if let Some(f) = solar_wind_pressure_force(
                                sun_to_body,
                                vel,
                                cfg.solar_wind_proton_density,
                                cfg.solar_wind_speed,
                                cfg.solar_wind_area,
                            ) {
                                let mut f = f;
                                // 日食（阴影锥）衰减：与光压共用同一几何（中心体在原点、太阳
                                // 在 `sun_position`）。默认关闭 → 不影响现有太阳风输出。
                                if cfg.enable_eclipse
                                    && let Some(central) = central_body
                                    && central.equatorial_radius > 0.0
                                {
                                    let att = crate::perturbation::eclipse_attenuation(
                                        pos,
                                        sun_position,
                                        central.equatorial_radius,
                                        mps_formula::celestial_data::SUN_EQ_RADIUS,
                                    );
                                    f *= att;
                                }
                                total_force += f;
                            }
                        }
                        // Chandrasekhar 动力学摩擦：背景介质的引力拖尾，反速度方向。
                        if cfg.enable_dynamical_friction
                            && cfg.friction_background_density > 0.0
                            && let Some(f) = dynamical_friction_force(
                                mass,
                                cfg.friction_background_density,
                                vel,
                                cfg.friction_coulomb_log,
                            )
                        {
                            total_force += f;
                        }
                        // Hut (1981) 平衡潮自旋同步力矩：默认关闭 → 现有输出逐位不变。
                        // 仅当开启且设有 central_body 作潮汐伴星时计算；力矩施加于下方与力一并注入。
                        // 自旋在并行阶段前已串行采样（见 `tidal_spins`）。
                        if cfg.enable_tidal
                            && cfg.tidal_radius > 0.0
                            && let Some(central) = central_body
                        {
                            let spin = tidal_spins.get(i).copied().unwrap_or(Vector::ZERO);
                            tidal_torque_vec = crate::perturbation::tidal_torque(
                                pos,
                                vel,
                                spin,
                                central.gm,
                                central.equatorial_radius,
                                cfg.tidal_radius,
                                cfg.love_number_k2,
                                cfg.tidal_q,
                            );
                        }
                    }

                    // SAFETY: 见上。`bodies_addr` 是 `self` 字段的地址，本闭包运行期间
                    // `self` 的其它字段仅共享读；每个 task 只 `get_mut` 自己的 handle
                    // → 写入槽完全不重叠。
                    let bodies =
                        unsafe { &mut *(bodies_addr as *mut rapier3d::dynamics::RigidBodySet) };
                    if let Some(body) = bodies.get_mut(handle) {
                        if total_force != Vector::ZERO {
                            body.add_force(total_force, true);
                        }
                        // 潮汐力矩（Hut 1981）：apply_torque_impulse 直接施加角冲量 = 力矩 × dt。
                        if tidal_torque_vec != Vector::ZERO {
                            body.apply_torque_impulse(tidal_torque_vec * dt, true);
                        }
                    }
                });
        }
    }

    #[allow(dead_code)]
    fn perturbation_for(&self, handle: RigidBodyHandle) -> Option<&PerturbationConfig> {
        let idx = handle.into_raw_parts().0 as usize;
        self.perturbations.get(idx).and_then(|c| c.as_ref())
    }
}

impl Clone for CosmosWorld {
    /// 深拷贝整个物理状态。`PhysicsPipeline` 不实现 `Clone`——它是无状态
    /// 工作对象（每次 `step` 重建临时结构），克隆用 `::new()` 恢复。
    fn clone(&self) -> Self {
        // radio 子世界（Java 独占句柄）不随 clone 复制：克隆体无 radio。
        Self {
            pipeline: PhysicsPipeline::new(),
            gravity: self.gravity,
            integration_parameters: self.integration_parameters,
            islands: self.islands.clone(),
            broad_phase: self.broad_phase.clone(),
            narrow_phase: self.narrow_phase.clone(),
            bodies: self.bodies.clone(),
            colliders: self.colliders.clone(),
            impulse_joints: self.impulse_joints.clone(),
            multibody_joints: self.multibody_joints.clone(),
            ccd_solver: self.ccd_solver.clone(),
            upstream_soft_bodies: self.upstream_soft_bodies.clone(),
            celestials: self.celestials.clone(),
            n_body_sources: self.n_body_sources.clone(),
            n_body_softening_sq: self.n_body_softening_sq,
            central_body: self.central_body,
            perturbations: self.perturbations.clone(),
            sun_position: self.sun_position,
            orbit_integration: self.orbit_integration,
            verlet_substeps: self.verlet_substeps,
            adaptive_substeps: self.adaptive_substeps,
            adaptive_tolerance: self.adaptive_tolerance,
            relativistic_correction: self.relativistic_correction,
            kahan_state: self.kahan_state.clone(),
            // scratch buffer 属于每帧工作内存，克隆副本从空开始（复用从首帧起复用）。
            scratch_tasks: Vec::new(),
            scratch_handles: Vec::new(),
            scratch_source_positions: Vec::new(),
            scratch_source_pos_gm: AlignedPosGm::new(),
            scratch_source_rotations: Vec::new(),
            scratch_source_positions_local: Vec::new(),
            scratch_source_pos_gm_local: AlignedPosGm::new(),
            scratch_celestial_local: Vec::new(),
            scratch_sun_local: Vector::ZERO,
            scratch_collider_updates: Vec::new(),
            kahan_src_buf: Vec::new(),
            advance_buf: Vec::new(),
            has_irregular_sources: false,
            shared_arena: None,
            arena_idx_map: Vec::new(),
            arena_idx_map_body_count: 0,
            arena_cmd_forces: Vec::new(),
            arena_cmd_torques: Vec::new(),
            radio: None,
            // 深拷贝保留帧图与帧内状态：克隆体有一致的刚体集合，帧内坐标因此
            // 仍然有效（与 `clone_shallow` 相反——那里刚体被丢弃）。
            frames: self.frames.clone(),
            timestamp_micros: self.timestamp_micros,
            // 域注册表与缓存一起深拷贝：卸载中的域在克隆体里也必须还是卸载的，
            // 否则克隆体会悄悄把冻结的体重新算起来。
            domains: self.domains.clone(),
        }
    }
}

/// 由天体自转速率与位置近似出大气的惯性系速度 `ω × r`。
/// 这里用叉乘；`^` 在 nalgebra 上也是叉乘别名，但为清晰用显式实现。
fn angular_velocity_of(body: &mps_formula::celestial_data::CelestialBody) -> Vector {
    // 简化：假设自转轴沿 +z，速率 = rotation_rate。
    // 真实模型可后续细化；当前足以给出赤道大气速度的方向。
    Vector::new(0.0, 0.0, body.rotation_rate)
}

// 显式实现 ω × r，避免依赖 nalgebra 的 `^` 运算符可读性。
trait CrossR {
    fn cross3(self, other: Vector) -> Vector;
}
impl CrossR for Vector {
    fn cross3(self, o: Vector) -> Vector {
        Vector::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
}
