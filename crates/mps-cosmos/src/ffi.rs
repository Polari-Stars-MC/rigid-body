//! mps-cosmos 的 C ABI 出口（FFI 层）。
//!
//! 由 `mps-jni`（JNI 路径）与 `mps-ffm`（FFM 路径）共同消费，
//! 作为 mps-cosmos 的唯一 C ABI 来源。本模块的符号由 cbindgen 生成
//! `crates/mps-cosmos/include/cosmos.h` —— 与 `mps-core` 的 `rigid_body.h`
//! 平行、互不耦合（[CLAUDE.md]：mps-cosmos 不介入 mps-core 的 C ABI）。
//!
//! 每个入口都过 `ffi_guard`（`catch_unwind`）：panic → `set_error(ERR_INTERNAL,
//! ...)` + 各入口自己的失败哨兵（与 mps-core/`src/rapier/error.rs` 同模式）。
//! workspace profile 的 `panic` 保持 **"unwind"**（根 `Cargo.toml`
//! `[profile.release]` 明文注释：cdylib 跑在 JVM 里，`"abort"` 会让
//! `catch_unwind` 失效、panic 直接杀死宿主进程），unwind 由 `ffi_guard` 兜住，
//! panics 不可能穿进 JVM。
//!
//! ### Handle 编码
//!
//! `cosmos_world_*` 返回 `*mut CosmosWorld`（Java 拥有，须伴 `cosmos_world_destroy`）。
//! builder 同理返回 `*mut RigidBodyBuilder`。插入后返回的 packed `u64` body
//! handle 与 JNI 侧 `pack_handle` 完全一致：`(idx << 32) | generation`，
//! 顺序与 `RigidBodyHandle::into_raw_parts()` 相同。**注意**：这不是
//! mps-core 的 `+1/-1` 编码，cosmos 用 raw parts。

use std::panic::{AssertUnwindSafe, catch_unwind};

use mps_formula::celestial_data::{MOONS, celestial_body_id_from_u32, get_celestial_body};
use mps_formula::error::set_error;
use mps_formula::ffi::Vec3;
use rapier3d::prelude::{RigidBodyHandle, Rotation, Vector};

// ERR_* come from the crate-local literal declarations (see `crate::error`)
// so cbindgen can emit them as `#define`s into `cosmos.h`.
use crate::error::{
    ERR_CAPACITY, ERR_INTERNAL, ERR_INVALID_ARGUMENT, ERR_NOT_FOUND, ERR_NULL_POINTER,
};

use crate::bodies::{CosmosRigidBodyBuilder, fixed_body_builder, satellite_builder};
use crate::frames::{FrameError, FrameId};
use crate::gravity::CelestialSource;
use crate::offset::{Offset, Position};
use crate::world::{CosmosWorld, CosmosWorldConfig, OrbitIntegration, StepResult, StepSkipReason};

/// 由 `CelestialBodyId`（整数 0..=9）拿 `&'static CelestialBody`；非法则 `N。
fn celestial_by_id(id: i32) -> Option<&'static mps_formula::celestial_data::CelestialBody> {
    let id = u32::try_from(id).ok()?;
    celestial_body_id_from_u32(id).map(get_celestial_body)
}

/// 单次 `*_snapshot` 调用允许的最大 body 容量（与 mps-core
/// `ffi::convert::MAX_OUTPUT_CAPACITY` 对齐——cosmos 不依赖 mps-core，
/// 此常量在本 crate 内独立定义；改动时请两边同步）。
const MAX_OUTPUT_CAPACITY: u32 = 1_000_000;

#[inline]
fn finite(values: &[f64]) -> bool {
    values.iter().all(|value| value.is_finite())
}

// Checks metadata only. Allocation validity and aliasing remain caller obligations.
fn buffer_len<T>(ptr: *const T, count: usize, stride: usize) -> Option<usize> {
    if ptr.is_null() {
        set_error(ERR_NULL_POINTER, "buffer is null");
        return None;
    }
    if !ptr.is_aligned() {
        set_error(ERR_INVALID_ARGUMENT, "buffer is misaligned");
        return None;
    }
    let len = count.checked_mul(stride);
    let bytes = len.and_then(|len| len.checked_mul(std::mem::size_of::<T>()));
    match bytes {
        Some(bytes)
            if bytes <= isize::MAX as usize && (ptr as usize).checked_add(bytes).is_some() =>
        {
            len
        }
        _ => {
            set_error(ERR_CAPACITY, "buffer length overflow");
            None
        }
    }
}

/// 把 `RigidBodyHandle` 打包为 `u64`：`((idx << 32) | generation) + 1`。
///
/// **必须 +1**：第一个插入的刚体句柄是 `(idx = 0, generation = 0)`，不偏移时打包结果就是 0，
/// 而整套 C ABI / JNI 都用 0 当"失败"哨兵 —— 有效句柄会被上层直接当成失败丢掉
/// （现象：插入明明成功，Java 侧读回却是 null）。与 `mps-core` 的 `pack_handle_parts` 同一处理。
fn pack_handle(h: RigidBodyHandle) -> u64 {
    let (idx, generation) = h.into_raw_parts();
    (((idx as u64) << 32) | (generation as u64)).wrapping_add(1)
}

/// 反解 `pack_handle` 产物。0（失败哨兵）解出 `u64::MAX`，查不到刚体。
fn unpack_handle(packed: u64) -> RigidBodyHandle {
    let raw = packed.checked_sub(1).unwrap_or(u64::MAX);
    let idx = ((raw >> 32) & 0xFFFF_FFFF) as u32;
    let generation = (raw & 0xFFFF_FFFF) as u32;
    RigidBodyHandle::from_raw_parts(idx, generation)
}

/// panic → `ERR_INTERNAL`，返回 `default`（FFI 边界统一兜底）。
fn ffi_guard<R>(default: R, f: impl FnOnce() -> R) -> R {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(value) => value,
        Err(_) => {
            set_error(ERR_INTERNAL, "internal panic");
            default
        }
    }
}

// ---------------------------------------------------------------------------
// Builder
// ---------------------------------------------------------------------------

/// 构造一个动态刚体 builder（质量 kg、初始位置/速度）。返回 `*mut` 给调用
/// 方；后续交给 `cosmos_world_insert_body` 插入。失败（panic）返回 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_satellite_builder(
    mass: f64,
    px: f64,
    py: f64,
    pz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    radius: f64,
) -> *mut CosmosRigidBodyBuilder {
    ffi_guard(std::ptr::null_mut(), || {
        if !finite(&[mass, px, py, pz, vx, vy, vz, radius]) || mass <= 0.0 || radius <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "satellite parameters must be finite and positive where required",
            );
            return std::ptr::null_mut();
        }
        Box::into_raw(Box::new(CosmosRigidBodyBuilder::new(satellite_builder(
            mass,
            Vector::new(px, py, pz),
            Vector::new(vx, vy, vz),
            radius,
        ))))
    })
}

/// 构造固定（静态）刚体 builder —— 适合做 n-body 引力源中心本体。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_fixed_body_builder(
    px: f64,
    py: f64,
    pz: f64,
) -> *mut CosmosRigidBodyBuilder {
    ffi_guard(std::ptr::null_mut(), || {
        if !finite(&[px, py, pz]) {
            set_error(ERR_INVALID_ARGUMENT, "position must be finite");
            return std::ptr::null_mut();
        }
        Box::into_raw(Box::new(CosmosRigidBodyBuilder::new(fixed_body_builder(
            Vector::new(px, py, pz),
        ))))
    })
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_linear_damping(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { builder.as_mut() } {
            b.as_inner_mut().linear_damping = value;
        }
    });
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_angular_damping(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { builder.as_mut() } {
            b.as_inner_mut().angular_damping = value;
        }
    });
}

#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_set_gravity_scale(
    builder: *mut CosmosRigidBodyBuilder,
    value: f64,
) {
    ffi_guard((), || {
        if let Some(b) = unsafe { builder.as_mut() } {
            b.as_inner_mut().gravity_scale = value;
        }
    });
}

/// **激活**平移锁定（动态刚体不再平动，仅可转动）。`RigidBodyBuilder::lock_translations`
/// 是消费 self 的链式 API，所以这里在**原地**改写：`ptr::read` 取出值、消费它、
/// 再 `ptr::write` 写回同一块内存。
///
/// 之前是 `Box::from_raw` → 变换 → `Box::into_raw(Box::new(..))` 并且丢掉新地址：
/// 旧内存被释放、`builder` 句柄变成悬垂指针，调用方下一次 set/insert 就是
/// use-after-free（分配器恰好复用同一地址时还会「看起来正常」）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_lock_translations(builder: *mut CosmosRigidBodyBuilder) {
    ffi_guard((), || {
        let Some(b) = (unsafe { builder.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "builder is null");
            return;
        };
        // SAFETY: `b` is a valid, aligned, uniquely-borrowed builder; `read`
        // moves the value out and `write` puts the transformed value back into
        // the same allocation, so no pointer handed out earlier is invalidated.
        unsafe {
            let owned = std::ptr::read(b).into_inner();
            std::ptr::write(b, CosmosRigidBodyBuilder::new(owned.lock_translations()));
        }
    });
}

/// 显式释放一个**未插入**的 builder。插入 `cosmos_world_insert_body` 后所有权
/// 已转移，**不要**再调本函数（会 double-free）。null 是 no-op。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_builder_destroy(builder: *mut CosmosRigidBodyBuilder) {
    ffi_guard((), || {
        if !builder.is_null() {
            drop(unsafe { Box::from_raw(builder) });
        }
    });
}

// ---------------------------------------------------------------------------
// World 生命周期与配置
// ---------------------------------------------------------------------------

/// 创建一个 `CosmosWorld`。
///
/// 参数：
/// - `dt`：积分步长（秒），合法范围 `0 < dt ≤ 30`；
/// - `solver_iterations`、`ccd_substeps`：rapier 求解器参数；
/// - `orbit_integration`：0 = `RapierForce`（默认），1 = `Verlet`，
///   2 = `Yoshida4`，3 = `Yoshida4Kahan`，4 = `ForestRuth8`，5 = `ForestRuth8Kahan`；
///   `6..=u32::MAX` 非法：返回 null（`ERR_INVALID_ARGUMENT`）——此前未识别的值
///   会静默落到 1 阶 `RapierForce`，调用方以为选了高阶积子实际在走半隐式欧拉；
/// - `verlet_substeps`：Verlet 路径的内部子步数（≥1，仅 `Verlet` 模式生效）；
/// - `n：n-body 互引力软化平方项（m²），0 表示无软化。
///
/// 失败（panic）返回 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_create(
    dt: f64,
    solver_iterations: u32,
    ccd_substeps: u32,
    orbit_integration: u32,
    verlet_substeps: u32,
    n_body_softening_sq: f64,
) -> *mut CosmosWorld {
    ffi_guard(std::ptr::null_mut(), || {
        if !dt.is_finite()
            || dt <= 0.0
            || dt > 30.0
            || !n_body_softening_sq.is_finite()
            || n_body_softening_sq < 0.0
        {
            set_error(ERR_INVALID_ARGUMENT, "invalid world integration parameters");
            return std::ptr::null_mut();
        }
        let orbit_integration = match orbit_integration {
            0 => OrbitIntegration::RapierForce,
            1 => OrbitIntegration::Verlet,
            2 => OrbitIntegration::Yoshida4,
            3 => OrbitIntegration::Yoshida4Kahan,
            4 => OrbitIntegration::ForestRuth8,
            5 => OrbitIntegration::ForestRuth8Kahan,
            // 6..=u32::MAX 显式拒绝而不是静默落回 RapierForce（见上方文档）。
            _ => {
                set_error(ERR_INVALID_ARGUMENT, "orbit_integration must be 0..=5");
                return std::ptr::null_mut();
            }
        };
        let cfg = CosmosWorldConfig {
            gravity: Vector::ZERO,
            dt,
            solver_iterations,
            ccd_substeps,
            n_body_softening_sq,
            central_body: None,
            orbit_integration,
            verlet_substeps: verlet_substeps.max(1),
            ..CosmosWorldConfig::default()
        };
        Box::into_raw(Box::new(CosmosWorld::new(cfg)))
    })
}

/// 销毁 `cosmos_world_create` 产出的世界。null 是 no-op。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_destroy(world: *mut CosmosWorld) {
    ffi_guard((), || {
        if !world.is_null() {
            drop(unsafe { Box::from_raw(world) });
        }
    });
}

/// 设太阳位置（光压方向参考）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_sun_position(world: *mut CosmosWorld, pos: Vec3) {
    ffi_guard((), || {
        if let Some(w) = unsafe { world.as_mut() } {
            w.set_sun_position(Vector::new(pos.x, pos.y, pos.z));
        }
    });
}

/// 设/改 n-body 中心天体（按整数 id：0=Sun..9=Neptune）。`id < 0` 清除。
/// 返回 1 成功 / 0 失败（world 为 null）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_central_body(world: *mut CosmosWorld, id: i32) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return 0,
        };
        let body = if id < 0 { None } else { celestial_by_id(id) };
        w.set_central_body(body);
        1
    })
}

/// 注册一个天体引力源。`celestial_id` 见 `cosmos_world_set_central_body`；
/// `max_sh_degree` 限制球谐展开最高阶（受 `body.max_degree` 上限约束）。
/// 返回注册到世界中的源索引（≥0 成功；-1 参数错 / world 为 null）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_celestial(
    world: *mut CosmosWorld,
    celestial_id: i32,
    max_sh_degree: u32,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return -1,
        };
        let body = match celestial_by_id(celestial_id) {
            Some(t) => t,
            None => return -1,
        };
        let src = CelestialSource::new(body, max_sh_degree);
        w.add_celestial(src) as i32
    })
}

/// 注册一个自然卫星（月球）引力源，按 `mps_formula::celestial_data::MOONS`
/// 数组下标查找。越界或空世界返回 -1，成功返回内部索引（与 `add_celestial` 同语义）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_moon(world: *mut CosmosWorld, moon_index: i32) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return -1,
        };
        let moon = match MOONS.get(moon_index as usize) {
            Some(m) => m,
            None => return -1,
        };
        w.add_moon(moon) as i32
    })
}

/// 把已插入的刚体登记为 n-body 互引力质点源（给定质量 kg）。
/// `body` 是 `cosmos_world_insert_body` 返回的 packed handle。返回 1 / 0。
///
/// `mass` 必须有限且为正——非法时返回 0（`ERR_INVALID_ARGUMENT`），不登记源
/// （与 `world::add_n_body` 的拒绝语义一致）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_add_n_body(world: *mut CosmosWorld, body: u64, mass: f64) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return 0,
        };
        if !mass.is_finite() || mass <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "n-body mass must be finite and positive",
            );
            return 0;
        }
        w.add_n_body(unpack_handle(body), mass);
        1
    })
}

/// 插入 builder，返回打包的 body 句柄（0 = 失败）。builder 所有权转移。
/// 连带把质量登记为 n-body 源。`mass` 非法（非有限/非正）时不登记源，但
/// builder 仍会被插入（返回其句柄）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_insert_body_as_gravity_source(
    world: *mut CosmosWorld,
    builder: *mut CosmosRigidBodyBuilder,
    mass: f64,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return u64::MAX,
        };
        if builder.is_null() {
            return u64::MAX;
        }
        let b = unsafe { Box::from_raw(builder) }.into_inner();
        pack_handle(w.insert_body_as_gravity_source(b, mass))
    })
}

/// 插入 builder，返回打包的 body 句柄（0 = 失败）。builder 所有权转移。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_insert_body(
    world: *mut CosmosWorld,
    builder: *mut CosmosRigidBodyBuilder,
) -> u64 {
    ffi_guard(u64::MAX, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return u64::MAX,
        };
        if builder.is_null() {
            return u64::MAX;
        }
        let b = unsafe { Box::from_raw(builder) }.into_inner();
        pack_handle(w.insert_body(b))
    })
}

/// 设置某刚体的环境扰动配置（大气阻力 + 太阳光压 + 太阳风动压 +
/// Chandrasekhar 动力学摩擦）。返回 1 / 0。
///
/// 全部数值参数须为有限值（0 = 未配置的合法值）：`N/`±Inf` 会经
/// atmospheric_drag / solar_pressure / solar_wind / dynamical_friction 直接把
/// 非有限值注进合力、污染积分态。非法 → 返回 0（`ERR_INVALID_ARGUMENT`），
/// 不触碰扰动表。`enable_*` 是 int 开关，不参与校验。
///
/// `sun_position` 通过 `cosmos_world_set_sun_position` 单独设置；太阳风方向
/// 复用 `sun_position → 刚体位置` 的世界方向。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_perturbation(
    world: *mut CosmosWorld,
    body: u64,
    drag_coefficient: f64,
    area: f64,
    enable_drag: i32,
    reflectivity: f64,
    optical_area: f64,
    enable_solar: i32,
    solar_wind_proton_density: f64,
    solar_wind_speed: f64,
    solar_wind_area: f64,
    enable_solar_wind: i32,
    friction_background_density: f64,
    friction_coulomb_log: f64,
    enable_dynamical_friction: i32,
) -> u8 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return 0,
        };
        if !finite(&[
            drag_coefficient,
            area,
            reflectivity,
            optical_area,
            solar_wind_proton_density,
            solar_wind_speed,
            solar_wind_area,
            friction_background_density,
            friction_coulomb_log,
        ]) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "perturbation parameters must be finite",
            );
            return 0;
        }
        w.set_perturbation(
            unpack_handle(body),
            crate::world::PerturbationConfig {
                drag_coefficient,
                area,
                enable_drag: enable_drag != 0,
                reflectivity,
                optical_area,
                enable_solar: enable_solar != 0,
                solar_wind_proton_density,
                solar_wind_speed,
                solar_wind_area,
                enable_solar_wind: enable_solar_wind != 0,
                friction_background_density,
                friction_coulomb_log,
                enable_dynamical_friction: enable_dynamical_friction != 0,
                enable_eclipse: false,
                enable_tidal: false,
                love_number_k2: 0.299,
                tidal_q: 12.0,
                tidal_radius: 0.0,
            },
        );
        1
    })
}

/// `ffi_guard` 的 panic 兜底哨兵：`i32::MIN` 不可能由任何合法 `StepResult`
/// 映射产生（合法返回集为 `>0`、`-1`、`-2`、`-3`、`-4`，见
/// [`cosmos_world_step`] 的文档）。旧实现复用 `-2`（`Skipped(NonFinite)`），
/// panic 会被 ABI 解码成「dt 非有限」被宿主静默吞掉。
const STEP_PANIC_SENTINEL: i32 = i32::MIN;

/// 推进一步，返回一个 `int` 编码的 `StepResult`：
/// - `>0`：`Stepped(n)` —— 实际推进的秒数 ×1000；
/// - `-1`：`Substepped`（拆子步完成）；
/// - `-2`：`Skipped(NonFinite)`（dt 为 NaN/Inf）；
/// - `-3`：`Skipped(NonPositive)`（dt ≤ 0）；
/// - `-4`：`Skipped(TooLarge)`（dt 超过 30s 硬上限）；
/// - [`i32::MIN`]：**panic 兜底哨兵**（[`STEP_PANIC_SENTINEL`]）——不可能与
///   任何合法返回混淆；此时已 `set_error(ERR_INTERNAL, "internal panic")`，
///   宿主可用 `abiLastErrorCode` 区分。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_step(world: *mut CosmosWorld, dt: f64) -> i32 {
    ffi_guard(STEP_PANIC_SENTINEL, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return -2,
        };
        match w.step(dt) {
            StepResult::Stepped(n) => ((n * 1000.0).round() as i64).max(1) as i32,
            StepResult::Substepped { .. } => -1,
            StepResult::Skipped(StepSkipReason::NonFinite) => -2,
            StepResult::Skipped(StepSkipReason::NonPositive) => -3,
            StepResult::Skipped(StepSkipReason::TooLarge) => -4,
        }
    })
}

/// 循环 ` 次推进 `dt`，任一步非法整批拒。
/// 返回 0 = 成功；1 = NonFinite；2 = NonPositive；3 = TooLarge。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_step_n(world: *mut CosmosWorld, dt: f64, n: u32) -> i32 {
    ffi_guard(1, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => return 1,
        };
        match w.step_n(dt, n) {
            Ok(()) => 0,
            Err(StepSkipReason::NonFinite) => 1,
            Err(StepSkipReason::NonPositive) => 2,
            Err(StepSkipReason::TooLarge) => 3,
        }
    })
}

/// 创建共享内存 arena（Java 零拷贝命令通道 + 状态回读）。
///
/// 写入 `out_address` / `out_size`（传 `n 可跳过对应输出）；返回的 `*mut CosmosWorld`
/// 不变。一个世界最多一个 arena，已存在则原样保留并返回 `false`。容量必须 >0 且
/// 不超过上限，总分配 ≤ 256 MiB。Java 侧用 `out_address`/`out_size` 把这块内存
/// 映射成 native-order 的 `ByteBuffer`，命令环写入 + body 槽零拷贝读取都走它。
///
/// # Safety
/// `world` 须为 `cosmos_world_create` 产出的有效指针或 null；`out_address` /
/// `out_size` 若为非负则指向 8 字节可写内存。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_create_shared_arena(
    world: *mut CosmosWorld,
    max_bodies: u32,
    max_commands: u32,
    out_address: *mut u64,
    out_size: *mut u64,
) -> i32 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_mut() } {
            Some(t) => t,
            None => {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
                return 0;
            }
        };
        if !out_address.is_null() {
            unsafe {
                *out_address = 0;
            }
        }
        if !out_size.is_null() {
            unsafe {
                *out_size = 0;
            }
        }
        if !w.create_shared_arena(max_bodies, max_commands) {
            set_error(
                ERR_INVALID_ARGUMENT,
                "arena create failed (exists or bad capacity)",
            );
            return 0;
        }
        if !out_address.is_null() {
            unsafe {
                *out_address = w.shared_arena_address();
            }
        }
        if !out_size.is_null() {
            unsafe {
                *out_size = w.shared_arena_size();
            }
        }
        1
    })
}

/// 销毁共享 arena（若有的话）。`n world 是 no-op。销毁前 Java 必须已释放映射
/// 该 arena 的 `ByteBuffer`，否则会 use-after-free。
///
/// # Safety
/// `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_destroy_shared_arena(world: *mut CosmosWorld) {
    ffi_guard((), || {
        if let Some(w) = unsafe { world.as_mut() } {
            w.destroy_shared_arena();
        }
    })
}

/// 取 arena 基地址（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的地址来源。
///
/// # Safety
/// `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_address(world: *const CosmosWorld) -> u64 {
    ffi_guard(0, || {
        unsafe { world.as_ref() }.map_or(0, |w| w.shared_arena_address())
    })
}

/// 取 arena 总字节大小（无 arena 时返回 0）。供 Java 映射 `ByteBuffer` 的容量来源。
///
/// # Safety
/// `world` 须为 `cosmos_world_create` 产出的有效指针或 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_get_shared_arena_size(world: *const CosmosWorld) -> u64 {
    ffi_guard(0, || {
        unsafe { world.as_ref() }.map_or(0, |w| w.shared_arena_size())
    })
}

/// 取刚体当前位置（3×f64）。`out` 指向 24 字节 native 缓冲（`Vec3`）。
/// 返回 1 成功 / -1 句柄无效或 world 为 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_translation_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut Vec3,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return -1,
        };
        let Some(p) = w.body_translation(unpack_handle(body)) else {
            return -1;
        };
        if let Some(o) = unsafe { out.as_mut() } {
            o.x = p.x;
            o.y = p.y;
            o.z = p.z;
        }
        1
    })
}

/// 取刚体当前线速度（3×f64）。返回 1 成功 / -1 失败。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_linvel_out(
    world: *const CosmosWorld,
    body: u64,
    out: *mut Vec3,
) -> i32 {
    ffi_guard(-1, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return -1,
        };
        let Some(v) = w.body_linvel(unpack_handle(body)) else {
            return -1;
        };
        if let Some(o) = unsafe { out.as_mut() } {
            o.x = v.x;
            o.y = v.y;
            o.z = v.z;
        }
        1
    })
}

/// 取刚体质量（kg）。`-1.0` 表示句柄无效 / world 为 null。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_mass(world: *const CosmosWorld, body: u64) -> f64 {
    ffi_guard(-1.0, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return -1.0,
        };
        w.body_mass(unpack_handle(body)).unwrap_or(-1.0)
    })
}

/// Hill 球半径（m）：刚体作为卫星时其自引力主导范围，与 Roche 极限互补。
///
/// 主星质量由 `cosmos_world_set_central_body` 注册的天体 GM/G 反算；卫星质量
/// 取自刚体本身；`semi_major_axis`（m）与 `eccentricity`（0..=1）由调用方提
/// 供。`N 表示无 `central_body` / 句柄无效 / 参数非法。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_hill_radius_for(
    world: *const CosmosWorld,
    body: u64,
    semi_major_axis: f64,
    eccentricity: f64,
) -> f64 {
    ffi_guard(f64::NAN, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return f64::NAN,
        };
        w.hill_radius_for(unpack_handle(body), semi_major_axis, eccentricity)
            .unwrap_or(f64::NAN)
    })
}

/// 当前动态刚体数量。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return 0,
        };
        w.dynamic_body_count() as u32
    })
}

/// 动态刚体数量（用于 sizing `cosmos_world_dynamic_body_snapshot` 调用）。
///
/// 与 [`cosmos_world_dynamic_body_count`] 在当前实现里返回相同数；
/// 单独导出独立计法以与 mps-core `world_dynamic_body_snapshot_count`
/// 的 ABI 形态对齐——Java 端可以以完全相同的 Java 代码模式先用
/// `cosmosWorldDynamicBodySnapshotCount` 拿到 N，分配 `long[N]` 与
/// `double[N * 7]`，再调 `cosmosWorldDynamicBodySnapshot` 拉一次全数据。
///
/// # Safety
/// `world` 可为 null（返回 0），其余情形须是 `cosmos_world_create` 产出的有效指针。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_snapshot_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => return 0,
        };
        w.dynamic_body_count() as u32
    })
}

/// 批量快照动态刚体的 handle + pose（7 f64/body：pos3 + quat4）。
///
/// 与 mps-core `world_dynamic_body_snapshot` 完全平行，目的同样：把每 tick
/// Java 端原本要按 N 次 `cosmos_body_translation_out` 往返取所有 pos 的
/// 路径合并成**一次 JNI 调用 + 一份连续 f64[]**——N=1000 卫星的取位延迟
/// 从 ~600 µs/tick 砍到 ~50 µs/tick（见 `性能分析.MD` §11.1 / §12.1，
/// M1 + L1 同根改动）。
///
/// # 布局
/// - `out_handles[i]`: `pack_handle = (idx << 32) | generation` —— 与
///   `cosmos_insert_body` / `cosmos_body_translation_out` 等所有 cosmos
///   body handle ABI 一致（**注意**：与 mps-core 的 `+1/-1` 编码不同）。
/// - `out_values[i * 7 .. i * 7 + 3]`：位置 `pos.x, pos.y, pos.z`
/// - `out_values[i * 7 + 3 .. i * 7 + 7]`：旋转 `quat.i, quat.j, quat.k, quat.w`
///   （与 rapier3d `Rotation::xyzw` 顺序一致，Java 端可以直接映射到
///   `Quatd(i, j, k, w)` 或 JOML `Quaterniond`）。
///
/// 只写动态刚体（`is_dynamic() == true`），跳过 fixed / kinematic —— 与
/// `dynamic_body_count` / `cosmosWorldDynamicBodySnapshotCount` 一致。容量
/// 不够时只填到 `capacity` 为止并返回实际数量；调用方应按 count 先分配。
///
/// # 返回值
/// 实际写入的 body 数；任一前置参数非法返回 0（并 `set_error`）：
/// - `world` null → `ERR_NULL_POINTER`，返回 0
/// - `out_handles` / `out_values` null，或 `capacity == 0`，
///   或 `capacity > MAX_OUTPUT_CAPACITY` → `ERR_CAPACITY`，返回 0
///
/// # Safety
/// `out_handles` 指向至少 `capacity` 个 `u64` 可写内存；`out_values` 指向
/// 至少 `capacity * 7` 个 `f64` 可写内存。`world` 须为 `cosmos_world_create`
/// 产出的指针或 null。调用方应在写入完成前不让另一线程同时操作这两个缓冲。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_dynamic_body_snapshot(
    world: *const CosmosWorld,
    out_handles: *mut u64,
    out_values: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let w = match unsafe { world.as_ref() } {
            Some(t) => t,
            None => {
                set_error(ERR_NULL_POINTER, "cosmos world is null");
                return 0;
            }
        };
        if out_handles.is_null() || out_values.is_null() {
            set_error(ERR_NULL_POINTER, "snapshot output buffer is null");
            return 0;
        }
        if capacity == 0 || capacity > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "invalid snapshot capacity");
            return 0;
        }

        let capacity = capacity as usize;
        let Some(value_capacity) = buffer_len(out_values, capacity, 7) else {
            return 0;
        };
        if buffer_len(out_handles, capacity, 1).is_none() {
            return 0;
        }
        let handles_out = unsafe { std::slice::from_raw_parts_mut(out_handles, capacity) };
        let values = unsafe { std::slice::from_raw_parts_mut(out_values, value_capacity) };

        // 两段式快照（与显式积子路径的 collect/advance 同款并行模式）：先按
        // 插入序收集动态体 handle，≥ SNAPSHOT_PARALLEL_MIN 个时把每体 7-f64
        // 位姿放到 rayon 池上保序计算（只读 bodies），最后串行回写调用方缓冲
        // ——输出与串行循环逐位一致（每体计算不变，槽互不重叠）。
        const SNAPSHOT_PARALLEL_MIN: usize = 128;
        // 闭包只捕获 `&RigidBodySet`（Sync）——`&CosmosWorld` 含非 Sync 的
        // `AlignedPosGm`（NonNull 对齐缓冲），不能整体跨线程共享。
        let bodies_set = w.bodies();
        let handles: Vec<RigidBodyHandle> = bodies_set
            .iter()
            .filter(|(_, body)| body.is_dynamic())
            .take(capacity)
            .map(|(h, _)| h)
            .collect();
        let poses: Vec<[f64; 7]> = if handles.len() >= SNAPSHOT_PARALLEL_MIN {
            {
                use rayon::prelude::*;
                handles
                    .par_iter()
                    .map(|&h| {
                        let body = &bodies_set[h];
                        let pos = body.translation();
                        let rot = body.rotation();
                        [pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w]
                    })
                    .collect()
            }
        } else {
            handles
                .iter()
                .map(|&h| {
                    let body = &bodies_set[h];
                    let pos = body.translation();
                    let rot = body.rotation();
                    [pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w]
                })
                .collect()
        };

        let written = poses.len();
        for (i, pose) in poses.iter().enumerate() {
            handles_out[i] = pack_handle(handles[i]);
            values[i * 7..i * 7 + 7].copy_from_slice(pose);
        }

        written as u32
    })
}

// ---------------------------------------------------------------------------
// Radio —— 星际无线电传播（Kelvin 空间坐标系）
// ---------------------------------------------------------------------------

/// 启用无线电子世界。之后天体可注册为反射体、收发器可注册/发射。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_enable_radio(world: *mut CosmosWorld) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.enable_radio();
        1
    })
}

/// 查询无线电子世界是否已启用。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_enabled(world: *const CosmosWorld) -> u8 {
    ffi_guard(0, || {
        unsafe { world.as_ref() }.map_or(0, |w| w.radio_enabled() as u8)
    })
}

/// 设置无线电波速（m/s）。Java 建完 cosmos 世界后调一次；非法值回落默认值。
/// 返回 1 成功 / 0 world 无效或未启用 radio。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_set_wave_speed(world: *mut CosmosWorld, speed: f64) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !w.radio_enabled() {
            return 0;
        }
        w.radio_set_wave_speed(speed);
        1
    })
}

/// 读回当前无线电波速（m/s）；world 无效或未启用 radio 返回 0。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_wave_speed(world: *const CosmosWorld) -> f64 {
    ffi_guard(0.0, || {
        unsafe { world.as_ref() }.map_or(0.0, |w| w.radio_wave_speed())
    })
}

/// 注册一个反射天体：`body` 是打包的刚体句柄（`pack_handle`），`radius` 米。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_add_reflector(
    world: *mut CosmosWorld,
    body: u64,
    radius: f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !radius.is_finite() || radius <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "reflector radius must be finite and positive",
            );
            return 0;
        }
        w.radio_add_reflector(unpack_handle(body), radius) as u8
    })
}

/// 移除反射天体。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_remove_reflector(world: *mut CosmosWorld, body: u64) {
    ffi_guard((), || {
        if let Some(w) = unsafe { world.as_mut() } {
            w.radio_remove_reflector(unpack_handle(body));
        }
    });
}

/// 注册/覆盖一个收发器节点。
///
/// 参数布局（全部 f64，按顺序）：
/// `id, px, py, pz, vx, vy, vz, dx, dy, dz, frequency, power, sensitivity,
///  rx_gain, tx_gain, beam_angle, owner_body, rx_beam_angle`。
/// `owner_body`：节点所属刚体句柄（飞船），0 表示无（用于跳过源自身反射）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_register_node(
    world: *mut CosmosWorld,
    values: *const f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if values.is_null() {
            set_error(ERR_NULL_POINTER, "node values is null");
            return 0;
        }
        let Some(len) = buffer_len(values, 18, 1) else {
            return 0;
        };
        let v = unsafe { std::slice::from_raw_parts(values, len) };
        // 发射功率必须有限：NaN/Inf 的 power 进不了传播公式（本字段虽不直接
        // 参与链路预算，但非法值代表调用方状态已坏，统一拒绝）。
        if !v[11].is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "node power must be finite");
            return 0;
        }
        w.radio_register_node(crate::radio::RadioNode {
            id: v[0] as u64,
            pos: Vector::new(v[1], v[2], v[3]),
            vel: Vector::new(v[4], v[5], v[6]),
            dir: Vector::new(v[7], v[8], v[9])
                .try_normalize()
                .unwrap_or(Vector::Z),
            frequency: v[10],
            power: v[11],
            sensitivity: v[12],
            rx_gain: v[13],
            tx_gain: v[14],
            beam_angle: v[15],
            rx_beam_angle: crate::radio::sanitize_beam_angle(v[17]),
            owner_body: (v[16] != 0.0).then_some(v[16] as u64),
        });
        1
    })
}

/// 注销收发器节点（`id` 按 u64 位型传入 f64 槽，即 `f64::from_bits(id)`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_unregister_node(world: *mut CosmosWorld, id: f64) {
    ffi_guard((), || {
        if let Some(w) = unsafe { world.as_mut() } {
            w.radio_unregister_node(id as u64);
        }
    });
}

/// 提交一个活跃信号（发射）。
///
/// 参数布局（f64，按顺序）：
/// `id, birth_ms, ox, oy, oz, ovx, ovy, ovz, odx, ody, odz,
///  frequency, energy, tx_gain, beam_angle, owner_body`
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_submit_signal(
    world: *mut CosmosWorld,
    values: *const f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if values.is_null() {
            set_error(ERR_NULL_POINTER, "signal values is null");
            return 0;
        }
        let Some(len) = buffer_len(values, 16, 1) else {
            return 0;
        };
        let v = unsafe { std::slice::from_raw_parts(values, len) };
        // 信号能量必须有限：NaN/Inf 的 energy 会沿 `energy · dist_att · att ·
        // rx_gain` 直接污染接收功率（NaN 结果或把噪声误判成可收包）。
        if !v[12].is_finite() {
            set_error(ERR_INVALID_ARGUMENT, "signal energy must be finite");
            return 0;
        }
        w.radio_submit_signal(crate::radio::ActiveSignal {
            id: v[0] as u64,
            birth_ms: v[1] as u64,
            origin: Vector::new(v[2], v[3], v[4]),
            origin_vel: Vector::new(v[5], v[6], v[7]),
            origin_dir: Vector::new(v[8], v[9], v[10])
                .try_normalize()
                .unwrap_or(Vector::Z),
            frequency: v[11],
            energy: v[12],
            tx_gain: v[13],
            beam_angle: v[14],
            owner_body: (v[15] != 0.0).then_some(v[15] as u64),
            schedule: Vec::new(),
            cursor: 0,
        });
        1
    })
}

/// 取走本轮传播结果：`out` 指向 `capacity * 4` 个 f64 缓冲，
/// 每条 = `signal_id, rx_node_id, received_power, received_frequency`（f64 位型存 id）。
/// 返回实际条数。
///
/// - `capacity == 0` → 返回 0（`ERR_INVALID_ARGUMENT`），先于 out 指针校验；
/// - `out` 为 null 且 `capacity > 0` → 返回 0（`ERR_NULL_POINTER`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_take_results(
    world: *mut CosmosWorld,
    out: *mut f64,
    capacity: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        // capacity == 0 先于 out 指针校验：0 容量不需要任何缓冲，报
        // `ERR_INVALID_ARGUMENT` 而不是把「调用方故意传 null + 0」误判成
        // `ERR_NULL_POINTER`。null out + **非 0** 容量仍是 `ERR_NULL_POINTER`。
        if capacity == 0 {
            set_error(ERR_INVALID_ARGUMENT, "capacity is zero");
            return 0;
        }
        if buffer_len(out, capacity as usize, 4).is_none() {
            return 0;
        }
        let results = w.radio_take_results();
        let n = results.len().min(capacity as usize);
        let out = unsafe { std::slice::from_raw_parts_mut(out, n * 4) };
        for (i, r) in results.iter().take(n).enumerate() {
            out[i * 4] = r.signal_id as f64;
            out[i * 4 + 1] = r.rx_node_id as f64;
            out[i * 4 + 2] = r.received_power;
            out[i * 4 + 3] = r.received_frequency;
        }
        n as u32
    })
}

/// 显式推进一轮无线电传播（节点/信号提交后调用；读取最新天体位置）。
/// 返回 1 成功 / 0 world 无效或未启用 radio。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_radio_step(world: *mut CosmosWorld) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !w.radio_enabled() {
            return 0;
        }
        w.radio_step();
        1
    })
}

/// 自动 recenter：仅当 `pivot` 刚体距世界原点超过 `threshold` 米时，以
/// pivot 位置为参考执行浮动原点重定位（见 `CosmosWorld::recenter`）。
///
/// 返回 1 = 已执行 recenter，`out_offset`（3×f64，24 字节）收到实际平移量；
/// 返回 0 = 未触发（距离未超阈值 / pivot 无效 / threshold 非法）或 world
/// 为 null——未触发不是错误，不写错误槽。`threshold <= 0` 视为非法配置，
/// 写 `ERR_INVALID_ARGUMENT`。
///
/// # Safety
/// `world` 必须是 `cosmos_world_create` 返回的指针（或 null）；`out_offset`
/// 为 null 时允许（调用方只要布尔结果），非 null 必须指向 3 个可写 f64。
#[unsafe(no_mangle)]
pub unsafe extern "C" fn cosmos_world_auto_recenter(
    world: *mut CosmosWorld,
    pivot: u64,
    threshold: f64,
    out_offset: *mut f64,
) -> u8 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !threshold.is_finite() || threshold <= 0.0 {
            set_error(
                ERR_INVALID_ARGUMENT,
                "threshold must be finite and positive",
            );
            return 0;
        }
        let (executed, offset) = w.auto_recenter(unpack_handle(pivot), threshold);
        if executed {
            if let Some(out) = unsafe { out_offset.as_mut() }
                .map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
            {
                out[0] = offset.x;
                out[1] = offset.y;
                out[2] = offset.z;
            }
            1
        } else {
            0
        }
    })
}

// ---------------------------------------------------------------------------
// 参考系图（ADR-0049 / ADR-0050）
// ---------------------------------------------------------------------------

/// 帧作用域登记结果的码（[ADR-0050](../../../docs/adr/0050-frame-scoped-bodies.md)）。
///
/// 与 `ERR_*`（`0..6`，通用 ABI 错误）分开编号：这组回答的是「**帧内动力学
/// 能不能用**」，宿主需要区分「参数不合法」与「这个模式/帧根本不支持」。
///
/// 全部带 `COSMOS_FRAME_` 前缀再进 `cosmos.h`——`OK` / `UNKNOWN_FRAME` 这种
/// 通用名会污染宿主预处理器的命名空间（与 `ERR_*` 是 C 生态既有约定不同，
/// 这组是本仓库新加的）。
pub const COSMOS_FRAME_OK: u32 = 0;
/// 帧不存在（跨图句柄 / 下标越界）。
pub const COSMOS_FRAME_UNKNOWN_FRAME: u32 = 1001;
/// 该帧带姿态但本 crate 无法承载其动力学（当前只在帧图不自洽时出现）。
///
/// [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md) 起转动帧**可以**
/// 承载动力学（科氏/离心已实现）；`1008` 才是新的「做不到」。
pub const COSMOS_FRAME_ROTATING: u32 = 1002;
/// 当前积分模式不支持帧作用域（`RapierForce` / `*Kahan`）。
pub const COSMOS_FRAME_UNSUPPORTED_MODE: u32 = 1003;
/// 坐标含 `N/`Inf`（含帧角速度非有限）。
pub const COSMOS_FRAME_NON_FINITE: u32 = 1004;
/// 刚体句柄不存在，或该体不在帧作用域里。
pub const COSMOS_FRAME_UNKNOWN_BODY: u32 = 1005;
/// 两帧不同根（没有公共坐标）。
pub const COSMOS_FRAME_DIFFERENT_ROOT: u32 = 1006;
/// 帧链深度超过 `MAX_FRAME_DEPTH`。
pub const COSMOS_FRAME_DEPTH_EXCEEDED: u32 = 1007;
/// 祖先帧也在转动：两级嵌套转动的伪力需要逐跳坐标变换，尚未实现。
///
/// 近似（把各级角速度直接相加）在共轴时恰好正确、非共轴时静默算错，所以拒绝。
pub const COSMOS_FRAME_NESTED_ROTATION: u32 = 1008;
/// 层级反序：子帧的 `FrameLevel` 没有严格深于父帧（ADR-0054）。
///
/// 这种图数值上能换算，但会绕开应有的公共祖先，把跨尺度换算推回「两个 `1e26`
/// 相减」。拒在建图时，而不是等轨迹悄悄偏了才发现。
pub const COSMOS_FRAME_LEVEL_OUT_OF_ORDER: u32 = 1009;
/// 星域格点索引超出 2^52：原点不再精确（ADR-0055）。
///
/// 星域之外的空间该由星系帧直接承载，而不是硬塞进星域。
pub const COSMOS_FRAME_SECTOR_OUT_OF_RANGE: u32 = 1010;
/// 宇宙域索引超出 256 位编码范围（ADR-0056）。
///
/// `BigInt` 类型无界，但 arena 槽 / JNI `byte[]` / C 缓冲是定长 96 字节。超宽时
/// **拒绝**而不是截断——截断会静默把两个相距极远的域叠成一个。
pub const COSMOS_FRAME_DOMAIN_OUT_OF_RANGE: u32 = 1011;
/// 宇宙域**文件存档**的 IO 错误（路径非法、目录不可写、归档缺失/损坏）。
///
/// 与帧图错误分开：文件系统不是帧图的事，混进上面那组码会让宿主以为「坐标系
/// 不自洽」，而实际只是磁盘满了或路径写错。
pub const COSMOS_FRAME_ARCHIVE_IO: u32 = 1012;
/// 存档路径被拒：不是**绝对**路径，或不是合法 UTF-8。
///
/// 单独一个码是因为它属于**调用方写错**（与磁盘满/文件缺失这类环境问题不同），
/// 宿主应当把自己的 bug 和环境的偶发失败分开处理。
pub const COSMOS_FRAME_ARCHIVE_PATH: u32 = 1013;
/// **世界级快照**的失败码：档案里的积分器序号/天体 id/体型不认识，或帧号与句柄
/// 对不上（[ADR-0058]）。
///
/// 单独一个码：这些不是「磁盘坏了」，而是「档案与本程序的世界模型不同源」。
/// 宿主该提示用户升级而不是重试。
///
/// [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
pub const COSMOS_FRAME_WORLD_INCOMPATIBLE: u32 = 1014;

/// 标准层级序号（ADR-0054 / ADR-0056）：宇宙 0 → **宇宙域 1** → 星系 2 →
/// 星域 3 → 多星标定点 4 → 恒星 5 → 行星 6 → 卫星 7。
///
/// `add_child` 只校验「子严格更深」。
///
/// # v3 的破坏性变化
///
/// 插入「宇宙域」一级后，原来的 1..6 全部 +1（星系 1→2 … 卫星 6→7）。所以
/// `mps-ffm::ABI_VERSION` 同步从 2 升到 3：宿主若按旧值硬编码层级号，必须重编。
pub const COSMOS_LEVEL_UNIVERSE: u32 = 0;
/// 宇宙域（BigInt 格点，ADR-0056）。见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_DOMAIN: u32 = 1;
/// 见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_GALAXY: u32 = 2;
/// 见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_SECTOR: u32 = 3;
/// 多恒星标定点：若干恒星的公共质心（ADR-0054）。
pub const COSMOS_LEVEL_BARYCENTER: u32 = 4;
/// 见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_STAR: u32 = 5;
/// 见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_PLANET: u32 = 6;
/// 见 [`COSMOS_LEVEL_UNIVERSE`]。
pub const COSMOS_LEVEL_SATELLITE: u32 = 7;

/// `FrameError` → 上面那组码。
fn frame_error_code(e: FrameError) -> u32 {
    match e {
        FrameError::UnknownFrame | FrameError::UnknownParent => COSMOS_FRAME_UNKNOWN_FRAME,
        FrameError::RotatingFrameNotSupported => COSMOS_FRAME_ROTATING,
        FrameError::UnsupportedIntegrationMode => COSMOS_FRAME_UNSUPPORTED_MODE,
        FrameError::NonFiniteOrigin => COSMOS_FRAME_NON_FINITE,
        FrameError::DifferentRoot => COSMOS_FRAME_DIFFERENT_ROOT,
        FrameError::DepthExceeded => COSMOS_FRAME_DEPTH_EXCEEDED,
        FrameError::NestedRotationNotSupported => COSMOS_FRAME_NESTED_ROTATION,
        FrameError::LevelOutOfOrder { .. } => COSMOS_FRAME_LEVEL_OUT_OF_ORDER,
        FrameError::SectorIndexOutOfRange => COSMOS_FRAME_SECTOR_OUT_OF_RANGE,
        FrameError::DomainIndexOutOfRange => COSMOS_FRAME_DOMAIN_OUT_OF_RANGE,
    }
}

/// 新建一个根帧，返回帧 id（`>= 1`；`0` = 失败）。
///
/// 帧 id 是**本世界内**的单调句柄，不复用、不可跨世界使用（跨世界传入会得到
/// [`COSMOS_FRAME_UNKNOWN_FRAME`]）。见
/// [ADR-0049](../../../docs/adr/0049-reference-frame-graph.md)。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_root(world: *mut CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.frames_mut().graph_mut().add_root().index() + 1
    })
}

/// 在 `parent` 下建子帧，原点相对父帧偏移 `(dx, dy, dz)` 米；返回子帧 id。
///
/// 静态帧（姿态恒等、不转）。要行星固连系这类**转动帧**用
/// [`cosmos_frame_add_child_spinning`]。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !finite(&[dx, dy, dz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin must be finite");
            return 0;
        }
        let parent = FrameId::from_index(parent.saturating_sub(1));
        match w
            .frames_mut()
            .graph_mut()
            .add_child(parent, Offset::new(dx, dy, dz), None)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 在 `parent` 下建一个**带标准层级**的子帧（[ADR-0054]，静态帧）。
///
/// `level` 是 `COSMOS_LEVEL_*`（0..=7）。父帧已声明层级且子层级没有严格更深时
/// 返回 `COSMOS_FRAME_LEVEL_OUT_OF_ORDER`——这条校验存在是因为「卫星挂在宇宙
/// 根下」数值上能算，但会绕开应有的公共祖先，让跨尺度换算回到「两个 `1e26`
/// 相减」。
///
/// 返回帧 id（`>= 1`；`0` = 失败）。
///
/// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child_leveled(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    level: u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::frames::FrameLevel;
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !finite(&[dx, dy, dz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin must be finite");
            return 0;
        }
        let Some(level) = u8::try_from(level).ok().and_then(FrameLevel::from_rank) else {
            set_error(ERR_INVALID_ARGUMENT, "level must be 0..=6");
            return COSMOS_FRAME_LEVEL_OUT_OF_ORDER;
        };
        let parent = FrameId::from_index(parent.saturating_sub(1));
        match w.frames_mut().graph_mut().add_child_leveled(
            parent,
            Offset::new(dx, dy, dz),
            None,
            Vector::ZERO,
            level,
        ) {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child_leveled rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 把某帧的原点设成若干质量点的**质量加权质心**（多恒星标定点，[ADR-0054]）。
///
/// `members` 是扁平的 `[x, y, z, mass, x, y, z, mass, ...]`（4 个 f64 一组），
/// 坐标在 `frame` 的**父帧**里表达。原点取 `Σmᵢrᵢ / Σmᵢ`，于是「谁绕谁」不必
/// 回答：各恒星都相对同一个点标定。
///
/// 用父帧坐标而不是根帧坐标是必须的：`1e26` 处算质心会把 `1e16` 的间距整个抹掉。
///
/// 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_barycenter(
    world: *mut CosmosWorld,
    frame: u32,
    members: *const f64,
    member_count: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        if member_count == 0 {
            set_error(ERR_INVALID_ARGUMENT, "member_count must be positive");
            return COSMOS_FRAME_NON_FINITE;
        }
        if members.is_null() {
            set_error(ERR_NULL_POINTER, "members is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        let flats = unsafe { std::slice::from_raw_parts(members, member_count as usize * 4) };
        if !flats.iter().all(|v| v.is_finite()) {
            set_error(ERR_INVALID_ARGUMENT, "barycenter members must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        // 每 4 个 f64 一组 `[x, y, z, mass]`；`as_chunks` 让「一组 4 个」在类型里
        // 就有保证（长度不整由上面的 `member_count * 4` 保证）。
        let (grouped, _) = flats.as_chunks::<4>();
        let points: Vec<(Vector, f64)> = grouped
            .iter()
            .map(|c| (Vector::new(c[0], c[1], c[2]), c[3]))
            .collect();
        let id = FrameId::from_index(frame.saturating_sub(1));
        if w.frames_mut().graph_mut().set_barycenter(id, &points) {
            COSMOS_FRAME_OK
        } else {
            set_error(ERR_INVALID_ARGUMENT, "barycenter rejected");
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// 把一个带帧体**跨帧重挂**（彗星捕获 / 逃逸，[ADR-0054]）。
///
/// 坐标经**最近公共祖先**换算、速度换基，然后重建根帧缓存视图。逃逸是反向调用
/// （行星帧 → 恒星帧），同一个入口。
///
/// 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码（`DIFFERENT_ROOT` 表示两帧不在
/// 同一棵树；失败时**不改任何状态**）。
///
/// [ADR-0054]: ../../../docs/adr/0054-cosmos-frame-hierarchy.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_reparent_frame(
    world: *mut CosmosWorld,
    body: u64,
    new_frame: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let handle = unpack_handle(body);
        if w.frames().state(handle).is_none() {
            set_error(ERR_NOT_FOUND, "body is not frame-scoped");
            return COSMOS_FRAME_UNKNOWN_BODY;
        }
        let frame = FrameId::from_index(new_frame.saturating_sub(1));
        // 走世界侧入口（它自己会重建碰撞分组与根帧缓存视图），并保留具体错误码：
        // 宿主需要区分「不同根」与「嵌套转动」。
        match w.reparent_frame(handle, frame) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "reparent rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 在 `galaxy` 下建一个**星域**帧，原点由 i64 均匀格点算出（[ADR-0055]）。
///
/// 星域是**均匀 i64 格点**：索引精确、原点精确、相邻星域间距恒等于 `2^edge_exp`。
/// 原点**不能**由调用方随便给——允许自由偏移就等于丢掉那三条精确性，所以这里只
/// 收索引与边长指数。
///
/// 返回帧 id（`>= 1`；`0` = 失败）。
///
/// `index_bytes` 指向 **48 字节**：三个分量各 16 字节**大端二进制补码**
/// （[`crate::sector::SECTOR_INDEX_BYTES`]）。这个形状是给 Java 的
/// ew BigInteger(byte[])` 用的——两端不需要任何字节序/符号位约定。
///
/// [ADR-0055]: ../../../docs/adr/0055-sector-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_sector(
    world: *mut CosmosWorld,
    galaxy: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::{SECTOR_INDEX_BYTES, SectorIndex, SectorLattice};
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let Some(lattice) = SectorLattice::new(edge_exp) else {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return COSMOS_FRAME_SECTOR_OUT_OF_RANGE;
        };
        let Some(raw) = (unsafe { index_bytes.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "index_bytes is null");
            return 0;
        };
        let mut buf = [0u8; SECTOR_INDEX_BYTES];
        // SAFETY: 调用方保证 `index_bytes` 指向 48 字节。
        buf.copy_from_slice(unsafe { std::slice::from_raw_parts(raw, SECTOR_INDEX_BYTES) });
        let index = SectorIndex::from_bytes(&buf);
        let galaxy = FrameId::from_index(galaxy.saturating_sub(1));
        match w
            .frames_mut()
            .graph_mut()
            .add_sector(galaxy, lattice, index)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_sector rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 读某帧的星域索引（写 48 字节大端补码）与边长指数。返回 `1` = 是星域帧，`0` = 不是。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_sector_out(
    world: *const CosmosWorld,
    frame: u32,
    out_index_bytes: *mut u8,
    out_edge_exp: *mut u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::SECTOR_INDEX_BYTES;
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        let Some(f) = w.frames().graph().frame(id) else {
            return 0;
        };
        let Some((index, edge_exp)) = f.sector() else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = index.to_bytes();
        // SAFETY: 调用方保证 `out_index_bytes` 可写 48 字节。
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_INDEX_BYTES);
        }
        if let Some(out) = unsafe { out_edge_exp.as_mut() } {
            *out = edge_exp;
        }
        1
    })
}

/// 把一个**星系坐标**点查成星域索引（写 48 字节大端补码）。
///
/// 返回 `1` = 查到，`0` = 图里还没有星域划分、坐标非有限、或索引超出 `2^52`。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_sector_of(
    world: *const CosmosWorld,
    x: f64,
    y: f64,
    z: f64,
    out_index_bytes: *mut u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::sector::SECTOR_INDEX_BYTES;
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let Some(index) = w.frames().graph().sector_of(Position::new(x, y, z)) else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = index.to_bytes();
        // SAFETY: 调用方保证 `out_index_bytes` 可写 48 字节。
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_INDEX_BYTES);
        }
        1
    })
}

/// 星域索引的**精确半径**（`2^52`），写 16 字节大端补码。
///
/// `MAX_SECTOR_INDEX` 的 ABI 形态。**必须走函数**：`#define` 会让 C 侧拿到
/// `1 << 52`——在 C 里那是 `int` 左移 52 位（未定义行为）。而且它是 `i128`，
/// 只能按 16 字节传。
///
/// 见 [ADR-0055](../../../docs/adr/0055-sector-lattice.md)。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_max_index_out(out_index_bytes: *mut u8) -> u32 {
    ffi_guard(0, || {
        use crate::sector::{SECTOR_COMPONENT_BYTES, SectorIndex};
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        let bytes = SectorIndex::new(crate::sector::MAX_SECTOR_INDEX, 0, 0).to_bytes();
        // 只写第一个分量（16 字节）——上限是一个数，不是三元组。
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, SECTOR_COMPONENT_BYTES);
        }
        1
    })
}

/// 每个索引分量在 FFI / JNI / arena 里占的字节数（16）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_component_bytes() -> u32 {
    ffi_guard(0, || crate::sector::SECTOR_COMPONENT_BYTES as u32)
}

/// 一个完整星域索引的字节数（48 = 3 × 16）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_index_bytes() -> u32 {
    ffi_guard(0, || crate::sector::SECTOR_INDEX_BYTES as u32)
}

/// 默认星域边长指数（`edge = 2^53 m ≈ 0.95 ly`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_sector_default_edge_exp() -> u32 {
    ffi_guard(0, || crate::sector::DEFAULT_SECTOR_EDGE_EXP)
}

// ── 宇宙域：BigInt 格点（ADR-0056）──────────────────────────────────
// 索引是 `num_bigint::BigInt`（无界），跨语言走 **96 字节**（3 分量 × 32 字节
// 大端补码）。Java 侧 `new BigInteger(byte[32])` 直接读。超过 256 位的索引被拒
// （`COSMOS_FRAME_DOMAIN_OUT_OF_RANGE`），不截断。

// （`COSMOS_FRAME_DOMAIN_OUT_OF_RANGE`），不截断。

/// 在 `universe` 下建一个**宇宙域**帧，原点由格点算出（[ADR-0056]）。
///
/// `index_bytes` 指向 **96 字节**（[`crate::domain::DOMAIN_INDEX_BYTES`]）。
/// 返回帧 id（`>= 1`；`0` = 失败）。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_domain(
    world: *mut CosmosWorld,
    universe: u32,
    edge_exp: u32,
    index_bytes: *const u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::{DOMAIN_INDEX_BYTES, DomainIndex, DomainLattice};
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let Some(lattice) = DomainLattice::new(edge_exp) else {
            set_error(ERR_INVALID_ARGUMENT, "edge_exp must be <= 1023");
            return COSMOS_FRAME_DOMAIN_OUT_OF_RANGE;
        };
        if index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "index_bytes is null");
            return 0;
        }
        let mut buf = [0u8; DOMAIN_INDEX_BYTES];
        // SAFETY: 调用方保证 `index_bytes` 指向 96 字节。
        buf.copy_from_slice(unsafe { std::slice::from_raw_parts(index_bytes, DOMAIN_INDEX_BYTES) });
        let index = DomainIndex::from_bytes(&buf);
        let universe = FrameId::from_index(universe.saturating_sub(1));
        match w
            .frames_mut()
            .graph_mut()
            .add_domain(universe, lattice, index)
        {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_domain rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 读某帧的宇宙域索引（写 96 字节）与边长指数。返回 `1` = 是域帧，`0` = 不是。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_domain_out(
    world: *const CosmosWorld,
    frame: u32,
    out_index_bytes: *mut u8,
    out_edge_exp: *mut u32,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::DOMAIN_INDEX_BYTES;
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        let Some(f) = w.frames().graph().frame(id) else {
            return 0;
        };
        let Some((index, edge_exp)) = f.domain() else {
            return 0;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        // 帧里的索引建图时已通过 256 位检查，这里必能编码。
        let Some(bytes) = index.to_bytes() else {
            set_error(ERR_INTERNAL, "stored domain index does not fit 256 bits");
            return 0;
        };
        // SAFETY: 调用方保证 `out_index_bytes` 可写 96 字节。
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, DOMAIN_INDEX_BYTES);
        }
        if let Some(out) = unsafe { out_edge_exp.as_mut() } {
            *out = edge_exp;
        }
        1
    })
}

/// 把一个**世界坐标**点查成宇宙域索引（写 96 字节）。
///
/// 返回 `1` = 查到，`0` = 图里还没有域划分、坐标非有限、或查出的索引超 256 位。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_domain_of(
    world: *const CosmosWorld,
    x: f64,
    y: f64,
    z: f64,
    out_index_bytes: *mut u8,
) -> u32 {
    ffi_guard(0, || {
        use crate::domain::DOMAIN_INDEX_BYTES;
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let Some(index) = w.frames().graph().domain_of(Position::new(x, y, z)) else {
            return 0;
        };
        let Some(bytes) = index.to_bytes() else {
            // 查出来的域号超宽：说明坐标远到 256 位都装不下，编码不了。
            set_error(ERR_INVALID_ARGUMENT, "domain index does not fit 256 bits");
            return COSMOS_FRAME_DOMAIN_OUT_OF_RANGE;
        };
        if out_index_bytes.is_null() {
            set_error(ERR_NULL_POINTER, "out_index_bytes is null");
            return 0;
        }
        // SAFETY: 调用方保证 `out_index_bytes` 可写 96 字节。
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), out_index_bytes, DOMAIN_INDEX_BYTES);
        }
        1
    })
}

/// 每个域索引分量的字节数（32）与完整索引的字节数（96）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_component_bytes() -> u32 {
    ffi_guard(0, || crate::domain::DOMAIN_COMPONENT_BYTES as u32)
}

/// 一个完整域索引的字节数（96 = 3 × 32）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_index_bytes() -> u32 {
    ffi_guard(0, || crate::domain::DOMAIN_INDEX_BYTES as u32)
}

/// 默认宇宙域边长指数（`2^80 m ≈ 1.21e24 m`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_default_edge_exp() -> u32 {
    ffi_guard(0, || crate::domain::DEFAULT_DOMAIN_EDGE_EXP)
}

// ── 宇宙域的生命周期：登记 / 卸载 / 加载（ADR-0056 §5）──────────────
// 域是**帧级静态**数据，所以这几个入口都是「按帧操作一次」，不在每体每步的热
// 路径上。返回值统一用 `COSMOS_FRAME_*` 码。

/// 把某个域帧纳入加载/卸载管理。返回 `0` = 成功。
///
/// 建完域帧（`cosmos_frame_add_domain`）后调一次。不登记也能用，只是无法卸载。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_register(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_register(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// **卸载**一个域：快照权威状态进缓存，并冻结域内动态体。
///
/// 卸载后该域内的体在 arena 里表现为**空槽**（`gen = 0`），宿主因此不再为它占
/// 镜像内存。已是卸载态返回 `0`（幂等）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_unload(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_unload(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// **加载**一个域：从缓存恢复帧状态与体内权威状态，并还原体型。
///
/// 已是加载态返回 `0`（幂等）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_load(world: *mut CosmosWorld, frame: u32) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_load(id) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// 该域是否已加载。返回 `1` = 已加载，`0` = 已卸载，`-1` = 该帧不是已登记的域。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_is_loaded(world: *const CosmosWorld, frame: u32) -> i32 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return -1;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_is_loaded(id) {
            Some(true) => 1,
            Some(false) => 0,
            None => -1,
        }
    })
}

/// 已加载的域数。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_loaded_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.domain_loaded_count() as u32
    })
}

/// 宇宙**时间戳**（秒）：整个世界共同的仿真时间轴（[ADR-0057]）。
///
/// 域归档时记下它，重载时据此算缺口。
///
/// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_time(world: *const CosmosWorld) -> i64 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.timestamp()
    })
}

/// 把时间轴设到某个时刻（离线续跑对齐历元）。返回 `0` = 成功。
///
/// 只改时间标签，不动任何体/帧状态；要「让世界演化到某时刻」用
/// [`cosmos_domain_restore_catch_up`]。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_set_time(world: *mut CosmosWorld, micros: i64) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        // 任何 i64 微秒都是合法时刻（含负值），所以没有「非法输入」分支。
        w.set_timestamp(micros);
        COSMOS_FRAME_OK
    })
}

/// **读档 + 补算到世界现在**（[ADR-0057]）。
///
/// 域被卸载了 Δt，重载时把 Δt 补上：只让该域的体参与积分，其余体临时冻结，然后
/// 按世界 `dt` 分步推进。补算**不推进世界时钟**（消耗的是积压）。
///
/// `out_steps`（可为 null）写入实际补了多少步；`out_gap`（可为 null）写入缺口秒数。
///
/// 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏/其它 IO。
///
/// [ADR-0057]: ../../../docs/adr/0057-universe-timestamp.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore_catch_up(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
    out_steps: *mut u32,
    out_gap: *mut i64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_restore_and_catch_up_from(id, &path) {
            Ok(report) => {
                if let Some(out) = unsafe { out_steps.as_mut() } {
                    *out = report.catch_up_steps;
                }
                if let Some(out) = unsafe { out_gap.as_mut() } {
                    *out = report.gap_micros;
                }
                COSMOS_FRAME_OK
            }
            Err(e) => store_error_code(e),
        }
    })
}

/// 已卸载的域数。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_unloaded_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.domain_unloaded_count() as u32
    })
}

/// 把 `(ptr, len)` 解成 UTF-8 路径。非 UTF-8/null 返回 `N。
fn path_from_raw(path: *const u8, len: u32) -> Option<std::path::PathBuf> {
    if path.is_null() || len == 0 {
        return None;
    }
    let bytes = unsafe { std::slice::from_raw_parts(path, len as usize) };
    std::str::from_utf8(bytes)
        .ok()
        .map(std::path::PathBuf::from)
}

/// 把 `StoreError` 映射成状态码，并把 io 细节写进 `last_error`。
fn store_error_code(e: crate::domain_store::StoreError) -> u32 {
    use crate::domain_store::StoreError;
    match e {
        StoreError::Frame(fe) => frame_error_code(fe),
        StoreError::Io(io) => {
            // 路径非绝对（`InvalidInput`）单独给一个码：那是**调用方写错了**，
            // 与「磁盘满/文件缺失」这类环境问题要能分开判断。
            if io.kind() == std::io::ErrorKind::InvalidInput {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                COSMOS_FRAME_ARCHIVE_PATH
            } else {
                set_error(ERR_INTERNAL, "domain archive io failure");
                COSMOS_FRAME_ARCHIVE_IO
            }
        }
    }
}

/// **卸载并归档**一个宇宙域到**绝对文件路径** `path`（[ADR-0056] §7）。
///
/// 路径必须是**绝对**的（`C:\saves\dom1.mpsdom`、`/saves/dom1.mpsdom`）：相对路径
/// 会随宿主的工作目录漂移，同一个域两次卸载可能落到不同文件。传相对路径返回
/// `COSMOS_FRAME_ARCHIVE_PATH`(1013) 且**不改动任何状态**。
///
/// 目标目录不存在会自动创建；写入是原子的（`.tmp` + `rename`）。
///
/// 返回 `0` = 成功；`1013` = 路径不是绝对/不是合法 UTF-8；`1012` = 其它 IO 失败；
/// 其余为 `COSMOS_FRAME_*` 帧图码。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_archive(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_archive_to(id, &path) {
            Ok(_stats) => COSMOS_FRAME_OK,
            Err(e) => store_error_code(e),
        }
    })
}

/// **从绝对文件路径**读回归档并恢复一个宇宙域（[ADR-0056] §7）。
///
/// 三道校验见 [`CosmosWorld::domain_restore`]：帧号必须匹配、归档引用的帧必须仍在
/// 帧图里、校验和必须对。任何一条不过都**不**改动世界状态。
///
/// 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏/其它 IO。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_domain_restore(
    world: *mut CosmosWorld,
    frame: u32,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.domain_restore_from(id, &path) {
            Ok(_report) => COSMOS_FRAME_OK,
            Err(e) => store_error_code(e),
        }
    })
}

/// **把整个世界存成快照**写到绝对路径（[ADR-0058]）。
///
/// 与会话级的 `cosmos_domain_archive` 不同：这条连**体的定义**（质量、主惯量、体型、
/// 阻尼、`gravity_scale`）与**引力源**（n-body 质点、天体 J 带谐）一起存，所以
/// 「存盘 → 进程退出 → 新进程读回 → 继续跑」成立。
///
/// 路径必须是**绝对**的（同 `cosmos_domain_archive`：相对路径随工作目录漂移）。
/// 目录不存在会自动创建；写入是原子的。
///
/// 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 写失败。
///
/// [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_save(
    world: *const CosmosWorld,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let store =
            crate::world_store::WorldStore::new(path.parent().unwrap_or(std::path::Path::new(".")));
        match store.save_archive_to(&path, &w.build_world_archive()) {
            Ok(_) => COSMOS_FRAME_OK,
            Err(e) if e.kind() == std::io::ErrorKind::InvalidInput => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                COSMOS_FRAME_ARCHIVE_PATH
            }
            Err(_) => {
                set_error(ERR_INTERNAL, "world snapshot write failed");
                COSMOS_FRAME_ARCHIVE_IO
            }
        }
    })
}

/// **冷启动**：从绝对路径读回世界快照并重建**整个**世界（[ADR-0058]）。
///
/// 语义是「变成那个世界」而不是「合并」：现有帧图/体/引力源会被清空。合并会在句柄
/// 冲突时产生一个谁都解释不清的混合体。
///
/// 返回 `0` = 成功；`1013` = 路径不是绝对；`1012` = 文件缺失/损坏；
/// `1014` = 档案与本程序的世界模型不同源（积分器序号/天体 id/体型不认识，或帧号与
/// 句柄对不上）。
///
/// [ADR-0058]: ../../../docs/adr/0058-world-snapshot.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_load(
    world: *mut CosmosWorld,
    path: *const u8,
    path_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_ARCHIVE_IO, || {
        use crate::world_store::WorldStoreError;
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_ARCHIVE_IO;
        };
        let Some(path) = path_from_raw(path, path_len) else {
            set_error(
                ERR_INVALID_ARGUMENT,
                "path is null/empty or not valid UTF-8",
            );
            return COSMOS_FRAME_ARCHIVE_PATH;
        };
        let store =
            crate::world_store::WorldStore::new(path.parent().unwrap_or(std::path::Path::new(".")));
        let archive = match store.load_archive_from(&path) {
            Ok(a) => a,
            Err(e) if e.kind() == std::io::ErrorKind::InvalidInput => {
                set_error(
                    ERR_INVALID_ARGUMENT,
                    "storage path rejected (must be absolute)",
                );
                return COSMOS_FRAME_ARCHIVE_PATH;
            }
            Err(_) => {
                set_error(ERR_INTERNAL, "world snapshot read failed");
                return COSMOS_FRAME_ARCHIVE_IO;
            }
        };
        match w.restore_world(&archive) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => {
                set_error(
                    ERR_INTERNAL,
                    match &e {
                        WorldStoreError::UnknownIntegrator(_) => "unknown integrator code",
                        WorldStoreError::UnknownCelestial(_) => "unknown celestial id",
                        WorldStoreError::UnknownCelestialName(_) => "unknown celestial name",
                        WorldStoreError::UnsupportedBodyType => "unsupported body type",
                        WorldStoreError::FrameIdMismatch { .. } => "frame id mismatch",
                        WorldStoreError::HandleMismatch { .. } => "body handle mismatch",
                        WorldStoreError::Frame(_) => "frame graph rejected the rebuild",
                        WorldStoreError::ArenaRejected { .. } => "arena capacity rejected",
                        WorldStoreError::UnknownRelativistic(_) => "unknown relativity mode",
                    },
                );
                COSMOS_FRAME_WORLD_INCOMPATIBLE
            }
        }
    })
}

/// 读某帧声明的层级序号（`0..=7`）；未声明返回 `-1`、帧不存在返回 `-2`。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_level(world: *const CosmosWorld, frame: u32) -> i32 {
    ffi_guard(-2, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return -2;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.frames().graph().frame(id) {
            Some(f) => f.level().map_or(-1, |l| l.rank() as i32),
            None => -2,
        }
    })
}

/// 设置某帧的**可读名字**（UTF-8，如 `"银河系"` / `"猎户臂 0 号星域"`）。
///
/// `n 为 null 或 ame_len == 0` = **清除**名字（「空名字」与「无名字」是同一件
/// 事，见 `FrameGraph::set_name`）。写入后它会随域存档一起落盘并在恢复时带回来
/// （[ADR-0056] §7）。
///
/// 名字**不参与任何计算**：改名前后 `step` 出的状态逐位相同。
///
/// 返回 `0` = 成功；`ERR_NULL_POINTER` = world 为 null；`ERR_INVALID_ARGUMENT` =
/// 不是合法 UTF-8；`ERR_CAPACITY` = 超长；`COSMOS_FRAME_UNKNOWN_FRAME` = 帧不存在。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_name(
    world: *mut CosmosWorld,
    frame: u32,
    name: *const u8,
    name_len: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        // 空串与 null 同义：都表示「没有名字」。存档里只有一个表示，否则往返之后
        // 「空名字」会冒充「无名字」。
        let text = if name.is_null() || name_len == 0 {
            None
        } else {
            if name_len > MAX_OUTPUT_CAPACITY {
                set_error(ERR_CAPACITY, "name is too long");
                return ERR_CAPACITY;
            }
            // SAFETY: 调用方保证 `n 可读 `n 字节。
            let bytes = unsafe { std::slice::from_raw_parts(name, name_len as usize) };
            match std::str::from_utf8(bytes) {
                Ok(s) => Some(s),
                Err(_) => {
                    set_error(ERR_INVALID_ARGUMENT, "name must be valid UTF-8");
                    return ERR_INVALID_ARGUMENT;
                }
            }
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        if w.frames_mut().graph_mut().set_name(id, text) {
            COSMOS_FRAME_OK
        } else {
            set_error(ERR_NOT_FOUND, "frame does not exist");
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// 读某帧名字的 **UTF-8 字节长度**（不含 NUL）。
///
/// 返回 `>= 0` = 字节数（`0` = 没有名字）；`-1` = 帧不存在。
///
/// 两段式读取的第一段：先问长度，再分配缓冲调 [`cosmos_frame_name_out`]。这样
/// ABI 既不用「猜一个够大的缓冲」，也不会把半个 UTF-8 码点写进调用方的内存。
///
/// **JNI 侧没有单独暴露这一条**：`cosmosFrameName` 内部就是这两段的合成，直接返回
/// `jstring`。这不是遗漏——两段式解决的是 C 调用方的**内存管理**问题（谁分配、
/// 多大），而 Java 的 `String` 由 JVM 管，暴露出来只会让宿主多做一次无意义的往返。
/// 所以这两个入口「无 JNI」是设计决定，不是覆盖缺口。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_name_len(world: *const CosmosWorld, frame: u32) -> i64 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return -1;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.frames().graph().frame(id) {
            Some(f) => f.name().map_or(0, |n| n.len() as i64),
            None => -1,
        }
    })
}

/// 把某帧名字的 UTF-8 字节写进 `out_name`（**不写 NUL**）。
///
/// 返回名字的**完整字节数**，与是否真的写入无关：
///
/// - `out_name` 非 null 且 `capacity >= 返回长度` → 已写入；
/// - 否则**一个字节都不写**，调用方按返回值扩容后重调（不会出现半截 UTF-8）。
///
/// `0` = 没有名字；`-1` = world 为 null 或帧不存在。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_name_out(
    world: *const CosmosWorld,
    frame: u32,
    out_name: *mut u8,
    capacity: u32,
) -> i64 {
    ffi_guard(-1, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return -1;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        let Some(f) = w.frames().graph().frame(id) else {
            return -1;
        };
        let Some(text) = f.name() else {
            return 0;
        };
        let len = text.len();
        if !out_name.is_null() && capacity as usize >= len {
            // SAFETY: 调用方保证 `out_name` 可写 `capacity >= len` 字节。
            unsafe {
                std::ptr::copy_nonoverlapping(text.as_ptr(), out_name, len);
            }
        }
        len as i64
    })
}

/// 在 `parent` 下建一个**转动**帧（行星固连系），原点偏移 `(dx, dy, dz)` 米、
///
/// 住进这种帧的体会拿到科氏力 `−2ω×v` 与离心力 `−ω×(ω×r)`（
/// [ADR-0051](../../../docs/adr/0051-rotating-frame-dynamics.md)）。帧姿态每 `step`
/// 按 `ω·dt` 前进，所以重演复现同样的 `dt` 序列就能逐位对齐。
///
/// 祖先帧也在转时返回 `COSMOS_FRAME_NESTED_ROTATION`（拒绝而非近似）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_add_child_spinning(
    world: *mut CosmosWorld,
    parent: u32,
    dx: f64,
    dy: f64,
    dz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if !finite(&[dx, dy, dz, wx, wy, wz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame origin/spin must be finite");
            return 0;
        }
        let parent = FrameId::from_index(parent.saturating_sub(1));
        // 初始姿态恒等：调用方若要「已转到某角度」，随后用
        // `cosmos_frame_set_rotation` 设。
        match w.frames_mut().graph_mut().add_child_spinning(
            parent,
            Offset::new(dx, dy, dz),
            None,
            Vector::new(wx, wy, wz),
        ) {
            Ok(id) => id.index() + 1,
            Err(e) => {
                set_error(ERR_INVALID_ARGUMENT, "frame add_child_spinning rejected");
                frame_error_code(e)
            }
        }
    })
}

/// 设置某帧的角速度（`0` = 停转）。返回 `0` = 成功，否则为 `COSMOS_FRAME_*` 码。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_angular_velocity(
    world: *mut CosmosWorld,
    frame: u32,
    wx: f64,
    wy: f64,
    wz: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[wx, wy, wz]) {
            set_error(ERR_INVALID_ARGUMENT, "angular velocity must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        let id = FrameId::from_index(frame.saturating_sub(1));
        if w.frames_mut()
            .graph_mut()
            .set_angular_velocity(id, Vector::new(wx, wy, wz))
        {
            COSMOS_FRAME_OK
        } else {
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// 设置某帧相对父帧的姿态（四元数 `(qi, qj, qk, qw)`）。
///
/// 与角速度独立：姿态是**当前角度**，角速度是它的变化率。`step` 只按角速度前进
/// 姿态，本入口用于把帧初始化到某个历元角度。
/// 返回 `0` = 成功，否则为 `COSMOS_FRAME_*` 码。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_set_rotation(
    world: *mut CosmosWorld,
    frame: u32,
    qi: f64,
    qj: f64,
    qk: f64,
    qw: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[qi, qj, qk, qw]) {
            set_error(ERR_INVALID_ARGUMENT, "rotation must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        // 本 fork 的 `Rotation` 就是裸四元数（`DVec4` 形态，xyzw 分量访问，
        // 不是 `UnitQuaternion` 包装）：没有 `try_normalize`，退化四元数要自己挡。
        // ABI 顺序是 `(qi,qj,qk,qw)`，`from_xyzw` 也是 `(x,y,z,w)`。
        let raw = Rotation::from_xyzw(qi, qj, qk, qw);
        let (qx, qy, qz, qw_c) = (raw.x, raw.y, raw.z, raw.w);
        let norm_sq = qx * qx + qy * qy + qz * qz + qw_c * qw_c;
        if !norm_sq.is_finite() || norm_sq <= f64::MIN_POSITIVE {
            set_error(ERR_INVALID_ARGUMENT, "quaternion is degenerate");
            return COSMOS_FRAME_NON_FINITE;
        }
        let rot = raw.normalize();
        let id = FrameId::from_index(frame.saturating_sub(1));
        if w.frames_mut().graph_mut().set_rotation(id, rot) {
            COSMOS_FRAME_OK
        } else {
            COSMOS_FRAME_UNKNOWN_FRAME
        }
    })
}

/// 读某帧相对父帧的角速度（3×f64）。返回 `1` = 写出，`0` = 帧不存在。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_angular_velocity_out(
    world: *const CosmosWorld,
    frame: u32,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return 0;
        };
        let id = FrameId::from_index(frame.saturating_sub(1));
        match w.frames().graph().frame(id) {
            Some(f) => {
                let omega = f.angular_velocity();
                out[0] = omega.x;
                out[1] = omega.y;
                out[2] = omega.z;
                1
            }
            None => 0,
        }
    })
}

/// 把刚体登记到 `frame` 下，**帧内坐标由调用方直接给**（`lx, ly, lz` 米）。
///
/// 这是多尺度场景的正确入口：从根帧坐标反推会丢位（`1e26 + 7e6 == 1e26`）。
/// 返回 `0` = 成功，其余为 [`COSMOS_FRAME_OK`] 的码。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_assign_frame_local(
    world: *mut CosmosWorld,
    body: u64,
    frame: u32,
    lx: f64,
    ly: f64,
    lz: f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_NON_FINITE, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_NON_FINITE;
        };
        if !finite(&[lx, ly, lz]) {
            set_error(ERR_INVALID_ARGUMENT, "frame-local position must be finite");
            return COSMOS_FRAME_NON_FINITE;
        }
        let frame = FrameId::from_index(frame.saturating_sub(1));
        match w.assign_frame_local(unpack_handle(body), frame, Position::new(lx, ly, lz)) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(e) => frame_error_code(e),
        }
    })
}

/// 取消刚体的帧作用域（回到根帧路径）。返回 `1` = 取消了，`0` = 本来就没有。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_detach_frame(world: *mut CosmosWorld, body: u64) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        u32::from(w.detach_frame(unpack_handle(body)))
    })
}

/// 取刚体的**帧内**位置（3×f64, 24 字节）；不带帧时写根帧位置并把返回置 0。
///
/// 返回 `1` = 写的是帧内坐标，`0` = 写的是根帧坐标（体不带帧）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_frame_local_out(
    world: *const CosmosWorld,
    body: u64,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        let handle = unpack_handle(body);
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return 0;
        };
        if let Some(state) = w.frames().state(handle) {
            let (x, y, z) = state.position.xyz();
            out[0] = x;
            out[1] = y;
            out[2] = z;
            return 1;
        }
        match w.body_translation(handle) {
            Some(p) => {
                out[0] = p.x;
                out[1] = p.y;
                out[2] = p.z;
                0
            }
            None => {
                set_error(ERR_NOT_FOUND, "body not found");
                0
            }
        }
    })
}

/// 取刚体所属帧 id（1 起）；不带帧返回 0。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_body_frame_id(world: *const CosmosWorld, body: u64) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.frames()
            .state(unpack_handle(body))
            .map_or(0, |s| s.frame.index() + 1)
    })
}

/// 当前带帧刚体数（`frames.is_active()` 的量化形式）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_framed_body_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.frames().len() as u32
    })
}

/// 帧数（含根帧；不含「已丢弃的槽」——本模块不提供删除）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_frame_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        w.frames().graph().len() as u32
    })
}

/// 两体之间的位移，**在最近公共祖先的坐标里**算（跨尺度引力的正确入口）。
///
/// 写 3×f64 到 `out_xyz`；返回 `0` = 成功，其余为 [`COSMOS_FRAME_OK`] 的码
/// （典型：两体分属不同根 → `DIFFERENT_ROOT`；任一不带帧 → `UNKNOWN_FRAME`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_separation_between_bodies(
    world: *const CosmosWorld,
    body_a: u64,
    body_b: u64,
    out_xyz: *mut f64,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let Some(out) =
            (unsafe { out_xyz.as_mut() }).map(|s| unsafe { std::slice::from_raw_parts_mut(s, 3) })
        else {
            set_error(ERR_NULL_POINTER, "out_xyz is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let Some(result) = w
            .frames()
            .separation(unpack_handle(body_a), unpack_handle(body_b))
        else {
            set_error(ERR_NOT_FOUND, "both bodies must be frame-scoped");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        match result {
            Ok(offset) => {
                let (x, y, z) = offset.xyz();
                out[0] = x;
                out[1] = y;
                out[2] = z;
                COSMOS_FRAME_OK
            }
            Err(e) => frame_error_code(e),
        }
    })
}

// ---------------------------------------------------------------------------
// 帧状态导出 / 回放（ADR-0052 v3 录制、ADR-0053 回放器）
// ---------------------------------------------------------------------------

/// 一个 scope 条目占几槽（12）。宿主算缓冲大小用。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_scope_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::SCOPE_SLOTS as u32)
}

/// 一个 attach 条目占几槽（8）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_attach_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::ATTACH_SLOTS as u32)
}

/// 把当前帧作用域状态导出成 **v3 录制的两段槽**，写进调用方缓冲。
///
/// 先传 `(null, 0, null, 0)` 查容量：返回值高 16 位是 scope **条目数**、
/// 低 16 位是 attach **条目数**（宇宙场景两者都是个位数到几十，16 位够）。再按
/// `条目数 × cosmos_frame_scope_slots()` / `× cosmos_frame_attach_slots()` 分配。
///
/// 也可以只导出其中一段（另一段指针传 `n 表示「不要」）。
///
/// 这两段就是 `debug_recording_push_frame_scope` /
/// `debug_recording_push_frame_attach` 的入参形状，调用方不需要自己换算。
/// 布局见 [ADR-0053](../../../docs/adr/0053-frame-replay-driver.md)。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_export_frame_slots(
    world: *const CosmosWorld,
    out_scopes: *mut f64,
    out_scope_items: u32,
    out_attaches: *mut f64,
    out_attach_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{ATTACH_SLOTS, SCOPE_SLOTS};
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let (scopes, attaches, _domains) = w.encode_frame_recording();
        let want_scopes = out_scopes.is_null();
        let want_attaches = out_attaches.is_null();
        if want_scopes && want_attaches {
            // 计数查询：低 16 位 scope 数、高 16 位 attach 数。
            // 域数走独立入口 `cosmos_world_export_frame_domains`——本入口是**已发布**
            // 的 ABI，返回值编码与参数表都不能改（AGENTS.md 的硬规则）。
            let s = (scopes.len() as u32) & 0xFFFF;
            let a = (attaches.len() as u32) & 0xFFFF;
            return (s << 16) | a;
        }
        if !want_scopes {
            if (out_scope_items as usize) < scopes.len() {
                set_error(ERR_CAPACITY, "scope buffer too small");
                return COSMOS_FRAME_UNKNOWN_FRAME;
            }
            let n = scopes.len() * SCOPE_SLOTS;
            let out = unsafe { std::slice::from_raw_parts_mut(out_scopes, n) };
            for (i, s) in scopes.iter().enumerate() {
                out[i * SCOPE_SLOTS..(i + 1) * SCOPE_SLOTS].copy_from_slice(s);
            }
        }
        if !want_attaches {
            if (out_attach_items as usize) < attaches.len() {
                set_error(ERR_CAPACITY, "attach buffer too small");
                return COSMOS_FRAME_UNKNOWN_FRAME;
            }
            let n = attaches.len() * ATTACH_SLOTS;
            let out = unsafe { std::slice::from_raw_parts_mut(out_attaches, n) };
            for (i, a) in attaches.iter().enumerate() {
                out[i * ATTACH_SLOTS..(i + 1) * ATTACH_SLOTS].copy_from_slice(a);
            }
        }
        COSMOS_FRAME_OK
    })
}

/// 把当前帧作用域的**宇宙域段**导出（v5，[ADR-0056]）。
///
/// 与 [`cosmos_world_export_frame_slots`] 分开一个入口而不是给它加参数：那个入口
/// 是**已发布**的 ABI（参数表与返回值编码都被宿主编译进二进制），加参数即破坏。
///
/// - `out_domains == null` → 只查询，返回**域条目数**；
/// - 否则返回 `0` = 成功，`COSMOS_FRAME_UNKNOWN_FRAME` = 缓冲不足。
///
/// 每项 `cosmos_frame_domain_slots()` 个 f64 槽，形状与
/// `debug_recording_push_frame_domain` 的入参一致。**不导出域段就等于录出来的帧
/// 丢掉域归属**，而动力学仍然逐位一致——这种缺失不会让任何数值测试变红。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_export_frame_domains(
    world: *const CosmosWorld,
    out_domains: *mut f64,
    out_domain_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::DOMAIN_SLOTS;
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let (_, _, domains) = w.encode_frame_recording();
        if out_domains.is_null() {
            return domains.len() as u32;
        }
        if (out_domain_items as usize) < domains.len() {
            set_error(ERR_CAPACITY, "domain buffer too small");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        let n = domains.len() * DOMAIN_SLOTS;
        let out = unsafe { std::slice::from_raw_parts_mut(out_domains, n) };
        for (i, d) in domains.iter().enumerate() {
            out[i * DOMAIN_SLOTS..(i + 1) * DOMAIN_SLOTS].copy_from_slice(d);
        }
        COSMOS_FRAME_OK
    })
}

/// 一个宇宙域条目占多少 f64 槽（`DOMAIN_SLOTS` 的 ABI 形态）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_domain_slots() -> u32 {
    ffi_guard(0, || crate::frame_replay::DOMAIN_SLOTS as u32)
}

/// 从 v3 录制的两段槽**恢复**帧作用域（读档继续跑）。
///
/// `scopes` / `attaches` 的形状与 [`cosmos_world_export_frame_slots`] 的输出、
/// `debug_recording_push_frame_*` 的入参完全一致——录下来喂回去不需要任何换算。
///
/// 语义是「把状态设成录制值」：已存在的帧被覆盖（含姿态与角速度），缺失的帧按
/// 拓扑补建，带帧体按 `packed_handle` 找回。所以调用方要先跑同样的场景构建拿到
/// 同样的句柄，再调本入口。
///
/// 返回 `0` = 成功，其余为 `COSMOS_FRAME_*` 码。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_frame_slots(
    world: *mut CosmosWorld,
    scopes: *const f64,
    scope_items: u32,
    attaches: *const f64,
    attach_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{ATTACH_SLOTS, ReplayError, SCOPE_SLOTS};
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let scope_slots: &[f64] = if scope_items == 0 {
            &[]
        } else if scopes.is_null() {
            set_error(ERR_NULL_POINTER, "scopes is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(scopes, scope_items as usize * SCOPE_SLOTS) }
        };
        let attach_slots: &[f64] = if attach_items == 0 {
            &[]
        } else if attaches.is_null() {
            set_error(ERR_NULL_POINTER, "attaches is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(attaches, attach_items as usize * ATTACH_SLOTS) }
        };

        match crate::frame_replay::restore_from_slots(w, scope_slots, attach_slots) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(ReplayError::FrameGraph(e)) => frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "frame slots are corrupt");
                COSMOS_FRAME_NON_FINITE
            }
        }
    })
}

/// **完整路径**：把一整段录制 blob 解码并应用到这个世界（含域段与跨帧重挂）。
///
/// 为什么需要这条：cosmos_world_restore_frame_slots 只吃 scope/attach 两段（那是
/// 已发布的 ABI 形状），域段要走 cosmos_world_restore_frame_domains 补一次。
/// 而**唯一能一次拿全部信息的路径**是 `frame_replay::decode_recording——它解析
/// 帧头、magic、每帧的事件/scope/attach/domain 四段。它以前**没有任何 C ABI 出口**，
/// 于是外部宿主只能走捷径，"录下来直接喂回去"这条最自然的用法反而要自己拼三次调用。
///
/// `blob` 是录制导出的 f64 槽（debug_recording_export 的输出）。`blob_items 是
/// **槽数**，不是字节数。
///
/// 返回 `0` = 成功；COSMOS_FRAME_NON_FINITE = blob 损坏；
/// COSMOS_FRAME_UNKNOWN_FRAME = 拓扑接不上（父帧不存在等）。
///
/// 语义是「按录制顺序逐帧应用」：同一帧号在后面的录制里出现时，后面的胜出——
/// 与 `restore_frame` 的「设成录制值」一致。
///
/// [ADR-0053]: ../../../docs/adr/0053-frame-replay-bit-exact.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_recording(
    world: *mut CosmosWorld,
    blob: *const f64,
    blob_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::ReplayError;
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        if blob.is_null() {
            set_error(ERR_NULL_POINTER, "blob is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        }
        // SAFETY: 调用方保证 `blob` 指向 `blob_items` 个 f64。
        let slots: &[f64] = unsafe { std::slice::from_raw_parts(blob, blob_items as usize) };
        let recordings = match crate::frame_replay::decode_recording(slots) {
            Ok(r) => r,
            Err(ReplayError::FrameGraph(e)) => return frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "recording blob is corrupt");
                return COSMOS_FRAME_NON_FINITE;
            }
        };
        for rec in &recordings {
            if let Err(e) = crate::frame_replay::restore_frame(w, rec) {
                return match e {
                    ReplayError::FrameGraph(fe) => frame_error_code(fe),
                    _ => {
                        set_error(ERR_INVALID_ARGUMENT, "recording blob is corrupt");
                        COSMOS_FRAME_NON_FINITE
                    }
                };
            }
        }
        COSMOS_FRAME_OK
    })
}

/// 一段录制 blob 里有多少帧（用于分配与校验；`0` = blob 太短/损坏）。
///
/// 配合 [cosmos_world_restore_recording] 使用：宿主先问帧数，再决定是否值得
/// 走完整路径（帧数很多时它比裸槽路径慢，因为它逐帧解析四段）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_recording_frame_count(blob: *const f64, blob_items: u32) -> u32 {
    ffi_guard(0, || {
        if blob.is_null() || blob_items < 2 {
            return 0;
        }
        // SAFETY: 调用方保证 `blob` 指向 `blob_items` 个 f64。
        let slots: &[f64] = unsafe { std::slice::from_raw_parts(blob, blob_items as usize) };
        match crate::frame_replay::decode_recording(slots) {
            Ok(r) => r.len() as u32,
            Err(_) => 0,
        }
    })
}

/// 从**裸域段**恢复帧的宇宙域归属（v5，[ADR-0056] §7）。
///
/// 为什么不给 `cosmos_world_restore_frame_slots` 加参数：那个入口是**已发布**的
/// ABI，加参数即破坏。域段走这条独立入口。
///
/// **不调它不会报错**——只是回放出来的世界丢掉 `Frame::domain()`，动力学仍逐位一致。
/// 真实录制走 `decode_recording` 会带上域表；而「录下来直接喂回去」的宿主必须显式
/// 补这一次。
///
/// `domain_items` 是**条目数**（不是槽数），每项 `cosmos_frame_domain_slots()` 槽。
/// 返回 `0` = 成功；`COSMOS_FRAME_NON_FINITE` = 槽损坏（非整数半肢等）。
///
/// [ADR-0056]: ../../../docs/adr/0056-universe-domain-lattice.md
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_restore_frame_domains(
    world: *mut CosmosWorld,
    domains: *const f64,
    domain_items: u32,
) -> u32 {
    ffi_guard(COSMOS_FRAME_UNKNOWN_FRAME, || {
        use crate::frame_replay::{DOMAIN_SLOTS, ReplayError};
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        };
        let domain_slots: &[f64] = if domain_items == 0 {
            &[]
        } else if domains.is_null() {
            set_error(ERR_NULL_POINTER, "domains is null");
            return COSMOS_FRAME_UNKNOWN_FRAME;
        } else {
            unsafe { std::slice::from_raw_parts(domains, domain_items as usize * DOMAIN_SLOTS) }
        };
        match crate::frame_replay::restore_domains_from_slots(w, domain_slots) {
            Ok(()) => COSMOS_FRAME_OK,
            Err(ReplayError::FrameGraph(e)) => frame_error_code(e),
            Err(_) => {
                set_error(ERR_INVALID_ARGUMENT, "domain slots are corrupt");
                COSMOS_FRAME_NON_FINITE
            }
        }
    })
}
// ---------------------------------------------------------------------------
// 预置天体目录：邻近恒星与系外行星（ADR-0059）
// ---------------------------------------------------------------------------

/// 用预置星表在银河系里建出其他恒星系（`Star` 帧 + 各自的 `Sector` 帧）。
///
/// `galaxy`：银河系帧。传 `0` 表示**没有**，本入口自己建一条
/// `Universe → Domain → Galaxy` 骨架；传非零则复用（通常是太阳系那条，避免出现
/// 两个银河系）。
///
/// 返回成功创建的 `Star` 帧数（失败返回 `ERR_*`）。`0` 也可能是「星表为空」——
/// 那是编译期常量，实际不会发生。
///
/// # 为什么用计数而不是输出数组
///
/// 帧号可以事后用 [`cosmos_frame_child_count`] / [`cosmos_frame_child_at`] 遍历，
/// 也可以按名字查（[`cosmos_frame_by_name`]）。给每个入口加输出指针会让 ABI 面
/// 膨胀，而真正需要的「建了多少」用一个计数就够。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_build_nearby_stars(world: *mut CosmosWorld, galaxy: u64) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        // FFI 的帧句柄是 **1-based**（  = 没有），帧图内部是 0-based：
        // 与 `cosmos_frame_set_name` 的 `frame.saturating_sub(1)` 同一约定。
        let galaxy = if galaxy == 0 {
            None
        } else {
            Some(crate::frames::FrameId::from_index(
                u32::try_from(galaxy - 1).unwrap_or(u32::MAX),
            ))
        };
        match crate::galaxy::build_nearby_stars(w, galaxy) {
            Ok(frames) => u32::try_from(frames.stars.len()).unwrap_or(u32::MAX),
            Err(e) => {
                set_error(COSMOS_FRAME_WORLD_INCOMPATIBLE, &format!("{e:?}"));
                COSMOS_FRAME_WORLD_INCOMPATIBLE
            }
        }
    })
}

/// 把星表里的恒星注册成引力源。`n` = 只注册最近的 `n` 颗，传 `0` 表示**全部**。
///
/// 返回注册了几个。注意这需要先调用 [`cosmos_world_build_nearby_stars`]
/// ——没有帧的源会被跳过。
///
/// `n` 的存在是因为**引力源数量直接决定每步成本**：29 颗恒星会让「只有一艘飞船」
/// 的场景每步算几十次引力，而多数场景只关心最近的那一颗。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_register_stellar_gravity(world: *mut CosmosWorld, n: u32) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        // 帧树里的恒星帧 = 已建好的那批。用名字回查，避免要求宿主保存句柄。
        let names: Vec<&'static str> = mps_formula::galaxy_data::NEARBY_STARS
            .iter()
            .map(|s| s.name)
            .collect();
        let mut frames = crate::galaxy::StellarFrames {
            galaxy: crate::frames::FrameId::from_index(0),
            sectors: std::collections::BTreeMap::new(),
            stars: Vec::new(),
        };
        for name in names {
            if let Some(f) = w.frames().graph().frame_by_name(name) {
                frames.stars.push((name, f));
            }
        }
        let take = if n == 0 {
            frames.stars.len()
        } else {
            n as usize
        };
        let count = if take >= frames.stars.len() {
            crate::galaxy::register_stellar_gravity(w, &frames)
        } else {
            crate::galaxy::register_nearest_stellar_gravity(w, &frames, take)
        };
        u32::try_from(count).unwrap_or(u32::MAX)
    })
}

/// 用预置系外行星数据建出 `Planet` 帧（挂在各自的母恒星帧下）。
///
/// 返回成功创建的 `Planet` 帧数。母恒星帧不存在时该行星被跳过——所以应当先调用
/// [`cosmos_world_build_nearby_stars`]。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_build_exoplanets(world: *mut CosmosWorld) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        // 重建恒星帧表（同上的名字回查）。
        let mut frames = crate::galaxy::StellarFrames {
            galaxy: crate::frames::FrameId::from_index(0),
            sectors: std::collections::BTreeMap::new(),
            stars: Vec::new(),
        };
        for s in mps_formula::galaxy_data::NEARBY_STARS {
            if let Some(f) = w.frames().graph().frame_by_name(s.name) {
                frames.stars.push((s.name, f));
            }
        }
        let exo = crate::exoplanets::build_exoplanet_systems(w, &frames);
        u32::try_from(exo.planets.len()).unwrap_or(u32::MAX)
    })
}

/// 把系外行星注册成引力源（`mass_earth` 未知的跳过）。返回注册了几个。
///
/// 需要先调用 [`cosmos_world_build_exoplanets`]。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_register_exoplanet_gravity(world: *mut CosmosWorld) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_mut() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        let mut frames = crate::exoplanets::ExoplanetFrames {
            planets: Vec::new(),
            per_host: std::collections::BTreeMap::new(),
        };
        for p in mps_formula::exoplanets::EXOPLANETS {
            if let Some(f) = w.frames().graph().frame_by_name(p.name) {
                frames.planets.push((p.name, f));
            }
        }
        let count = crate::exoplanets::register_exoplanet_gravity(w, &frames);
        u32::try_from(count).unwrap_or(u32::MAX)
    })
}

/// 某个天体引力源在**根帧**里的质心位置。返回 `1` = 成功、`0` = 失败。
///
/// 需要它的理由：[`CelestialSource::position`] 的口径随 `frame` 变化——声明了帧
/// 就是**帧内**坐标。想拿「这根恒星在根帧里到底在哪」必须按帧图换算，也就是走这个
/// 入口。`index` 是 `0..cosmos_world_celestial_count()`。
///
/// 位置写进 `out`（3 个 `f64`，`x y z`）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_celestial_root_position(
    world: *const CosmosWorld,
    index: u32,
    out: *mut f64,
) -> u32 {
    ffi_guard(ERR_NULL_POINTER, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return ERR_NULL_POINTER;
        };
        if out.is_null() {
            set_error(ERR_NULL_POINTER, "out is null");
            return ERR_NULL_POINTER;
        }
        let Some(p) = w.celestial_root_position(index as usize) else {
            set_error(
                COSMOS_FRAME_WORLD_INCOMPATIBLE,
                "celestial index or frame invalid",
            );
            return COSMOS_FRAME_WORLD_INCOMPATIBLE;
        };
        unsafe {
            *out = p.x;
            *out.add(1) = p.y;
            *out.add(2) = p.z;
        }
        0
    })
}
/// 按**名字**查帧，返回帧号（`>= 1`）；`0` = 没找到。
///
/// 名字是宿主与数据层之间的天然键：预置星表用恒星名、系外行星用行星名、恒星系用
/// 星域索引描述。有了它，`build_*` 入口不必输出句柄数组，宿主也不必自己遍历帧树。
///
/// 同名帧返回**第一个**；要全部用遍历。`name` 为 null 或 `name_len == 0` 时返回 `0`
/// （空名字不是一个键——空串与 null 在 `cosmos_frame_set_name` 里同义）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_frame_by_name(
    world: *const CosmosWorld,
    name: *const u8,
    name_len: u32,
) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        if name.is_null() || name_len == 0 {
            return 0;
        }
        if name_len > MAX_OUTPUT_CAPACITY {
            set_error(ERR_CAPACITY, "name is too long");
            return 0;
        }
        // SAFETY: 调用方保证 `name` 可读 `name_len` 字节。
        let bytes = unsafe { std::slice::from_raw_parts(name, name_len as usize) };
        let Ok(text) = std::str::from_utf8(bytes) else {
            set_error(ERR_INVALID_ARGUMENT, "name must be valid UTF-8");
            return 0;
        };
        match w.frames().graph().frame_by_name(text) {
            Some(id) => id.index().saturating_add(1),
            None => 0,
        }
    })
}

/// 天体引力源的数量（`0..count` 是最近一次 `cosmos_world_celestial_root_position`
/// 的合法 `index` 范围）。
#[unsafe(no_mangle)]
pub extern "C" fn cosmos_world_celestial_count(world: *const CosmosWorld) -> u32 {
    ffi_guard(0, || {
        let Some(w) = (unsafe { world.as_ref() }) else {
            set_error(ERR_NULL_POINTER, "cosmos world is null");
            return 0;
        };
        u32::try_from(w.celestials().len()).unwrap_or(u32::MAX)
    })
}
