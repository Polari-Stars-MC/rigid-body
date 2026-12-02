// mps-test - extracted integration tests for mps-core physics engine
// Each module mirrors a rapier submodule from mps-core

// 这个 crate 只是在 `cfg(test)` 下才有内容：它的全部产出都是 `#[test]`
// 函数，而 `#[test]` 函数**只在测试构建里存在**。于是非测试构建（`cargo build
// -p mps-test`，以及 `clippy --all-targets` 顺带编出的那个 lib 目标）里模块
// 检索不到任何使用者，会报 unused_imports / dead_code。
//
// 这两条 lint 在这个构建模式下没有意义——不是「有死代码要清」，而是「整个
// crate 在这个模式下本来就该是空的」。所以按 not(test) 精确豁免，**不用**
// 无条件 allow：测试构建（也就是唯一有意义的构建）里这两条 lint 照常生效，
// 真出现了未使用的 import 一样会红。
//
// 另一条路是把各文件的顶层 `#[test]` 收进 `#[cfg(test)] mod tests { … }`
// （库里 130/155 个文件是这么写的，这是约定）。但剩下 21 个偏离文件里有
// 跨文件引用的顶层 helper，整体搬迁会同时改掉测试全名，收益只到 lint 这一层，
// 不值得。真要在结构上统一，应当单开一轮做全量迁移。
#![cfg_attr(not(test), allow(unused_imports, dead_code))]

pub mod cosmos {
    pub mod abi_contract;
    pub mod arena;
    pub mod bodies;
    pub mod celestial_rotation;
    pub mod central_body_switch;
    pub mod convergence;
    pub mod cross_world;
    pub mod domain;
    pub mod domain_registry;
    pub mod domain_store;
    pub mod drag_terminal_velocity;
    pub mod drift_matrix;
    pub mod error;
    pub mod exoplanets;
    pub mod ffi;
    pub mod flight;
    pub mod frame_replay;
    pub mod frame_scope;
    pub mod frames;
    pub mod galaxy;
    pub mod gravity;
    pub mod hohmann_transfer_validation;
    pub mod integrator;
    pub mod long_orbit;
    pub mod offset;
    pub mod orbit;
    pub mod orbit_diagnostics;
    pub mod perturbation;
    pub mod precision_at_scale;
    pub mod radio;
    pub mod sector;
    pub mod solar_system;
    pub mod world;
    pub mod world_store;
}

pub mod rapier {
    pub mod acoustics;
    pub mod acoustics_ffi;
    pub mod aerodynamics;
    pub mod analytic_reference;
    pub mod anvilkit;
    pub mod articulation;
    pub mod astrocalc;
    pub mod astrophysics;
    pub mod balloon;
    pub mod batch;
    pub mod bessel;
    pub mod biomechanics;
    pub mod body_spatial_index;
    pub mod bounds;
    pub mod bridge;
    pub mod celestial_data;
    pub mod chaos;
    pub mod character_body;
    pub mod cloth;
    pub mod collider;
    pub mod collision_mode;
    pub mod compat;
    pub mod conservation_laws;
    pub mod contact_mechanics;
    pub mod continuum;
    pub mod control_theory;
    pub mod controller;
    pub mod convex_decomposition;
    pub mod cosmology;
    pub mod crbtree;
    pub mod cross_validate;
    pub mod debug_recording;
    pub mod disasters;
    pub mod disciplines;
    pub mod dop;
    pub mod electromagnetism;
    pub mod emag;
    pub mod ephemeris;
    pub mod ephemeris_bodies;
    pub mod error;
    pub mod events;
    pub mod exoplanets;
    pub mod ffi;
    pub mod ffi_finiteness;
    pub mod fluid;
    pub mod fluid_sph;
    pub mod force_queue;
    pub mod force_queue_integration;
    pub mod forces;
    pub mod fracture;
    pub mod fracture_mesh;
    pub mod galaxy_data;
    pub mod stellar_bodies;
    // 真实物理验证系列：摩擦/恢复系数能量学（库仑锥 + 反弹速度比 + 静摩擦保持）
    pub mod friction_restitution_energy;
    pub mod galactic_dynamics;
    pub mod granular;
    // 真实物理验证系列：颗粒休止角（摩擦单调性 + 对称/守恒）
    pub mod granular_repose;
    pub mod gravitational_models;
    pub mod hair;
    pub mod heliophysics;
    pub mod high_energy_astro;
    pub mod integrators;
    pub mod interaction;
    pub mod joints;
    pub mod material_mechanics;
    pub mod math;
    pub mod matmech;
    pub mod minecraft;
    pub mod molecular;
    pub mod motors;
    pub mod neural;
    pub mod nuclear;
    pub mod nucphys;
    pub mod parallel;
    pub mod performance_matrix;
    pub mod physchem;
    pub mod planetary_science;
    pub mod plasma;
    pub mod plasma_ffi;
    pub mod qphys;
    pub mod quantum;
    pub mod query;
    pub mod record_replay;
    pub mod registry;
    pub mod rel;
    pub mod relativity;
    pub mod rigid_body;
    pub mod rope;
    pub mod rope_knot;
    pub mod rotor;
    pub mod rtree;
    pub mod scientists;
    pub mod sensor;
    pub mod servo_body;
    pub mod shared_arena;
    pub mod sleep_wake;
    pub mod soft_body;
    pub mod soft_data;
    pub mod soft_upstream;
    pub mod softbody;
    pub mod spaceflight;
    pub mod stellar;
    pub mod superfluidity;
    pub mod terrain_gravity;
    pub mod thermo;
    pub mod thermodynamics;
    pub mod tire_model;
    pub mod topology;
    pub mod trajectory;
    pub mod transmission;
    pub mod tyndall;
    pub mod tyndall_particles;
    pub mod tyndall_scene;
    pub mod tyndall_spectral;
    pub mod vehicle;
    pub mod volcano;
    pub mod voronoi;
    pub mod voxel;
    pub mod wave_optics;
    pub mod world;

    // CI守门测试：跨 crate 模块镜像对齐 (OPTIMIZATION.md §8)。
    pub mod verify_module_mirror;
    // ABI 锁定测试：pin shared_arena constants (OPTIMIZATION.md §10)。
    pub mod arena_compat;
    // 跨 crate 错误码一致性 (OPTIMIZATION.md §1 可选加固)。
    pub mod error_consistency;
    // 跨 crate 版本锁定 (ARENA_VERSION ↔ ABI_VERSION, OPTIMIZATION.md §N6)。
    pub mod version_consistency;
    // mps-web metrics.rs ↔ source counts 同步 (OPTIMIZATION.md §N3)。
    pub mod verify_metrics_sync;
}

// mps-ffm 探针库契约守门（公式层 JNI/FFM 兼容性）——不属于 rapier 镜像树。
pub mod ffm_probe;

// 文档索引一致性守门（docs/ 可达性、相对链接、文档数字一致性
// docs 指针）——不属于 rapier 镜像树。
pub mod docs_index_consistency;

// mps-web locale coverage guard — kept outside source crates per repository rules.
pub mod web_i18n_coverage;

// ABI symbol guard: every name declared in `rigid_body.h` / `cosmos.h` must be
// linkable in the default build, so the header cannot promise a symbol that a
// `#[cfg(feature = ...)]` block compiles out.
pub mod abi_symbols;

//  守门：源 crate 不得内联 #[cfg(test)] 模块（测试一律住 mps-test）。
pub mod no_inline_cfg_test;

// 每个 extern "C" 必须套 ffi_guard/ffi_scalar（AGENTS.md 硬性规定）——
// 跨整个 rapier 树 + cosmos ffi 的横向审计，不属于镜像树。
pub mod verify_ffi_guard;

// Java fixture declarations must remain exact matches for JNI macro exports.
pub mod jni_signature_consistency;

// JNI null-argument guards: the entries that read a `T` by value out of a caller
// `long` buffer must report ERR_NULL_POINTER instead of faulting the JVM, and the
// builder handle must survive `cosmosBuilderLockTranslations`.
pub mod jni_null_args;

// 精度阶梯对比：f64 / i128 / robust / 精确有理数 的精度·速度·内存，
// 是  的落地守门。跨精度层，不属于镜像树。
pub mod precision_ladder;
