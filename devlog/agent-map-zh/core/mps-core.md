# mps-core — 通用物理世界与 `mps_*` C ABI

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-core.md](../../agent-map/core/mps-core.md) · **相邻** [mps-formula](../formula/mps-formula.md)、[mps-arena](../arena/mps-arena.md)、[mps-jni](../host/mps-jni.md)

**负责** 基于 rapier 的通用物理世界和全部 `mps_*` 入口：79k 行、90 个文件、1142 个 C 导出；[rigid_body.h](../../../crates/mps-core/include/rigid_body.h) 有 17,023 行。**依赖** formula、arena、mode-abi、`rapier3d-f64`。

**入口** [rapier/mod.rs](../../../crates/mps-core/src/rapier/mod.rs) —— 87 个模块，这个文件本身就是模块地图；它还重新导出了约 25 个 formula 模块，所以那些名字在两个 crate 里都会出现。

## 文件在哪

| 分组 | 模块 |
| --- | --- |
| 世界、刚体、碰撞体、句柄 | [world.rs](../../../crates/mps-core/src/rapier/world.rs)、`rigid_body.rs`、`collider.rs`、`registry.rs`、`bounds.rs`、`compat.rs` |
| 查询与空间索引 | [query.rs](../../../crates/mps-core/src/rapier/query.rs)、`rtree.rs`、`crbtree.rs`、`dop.rs`、`body_spatial_index.rs` |
| 事件（碰撞、接触力、传感器） | [events.rs](../../../crates/mps-core/src/rapier/events.rs)、`sensor.rs` |
| 约束与角色控制 | [joints.rs](../../../crates/mps-core/src/rapier/joints.rs)、`articulation.rs`、`character_body.rs`、`controller.rs` |
| 载具、绳索、布料、毛发 | `vehicle.rs`、`tire_model.rs`、`servo_body.rs`、`rope.rs`、`rope_knot.rs`、`cloth.rs`、`hair.rs` |
| 软体 | [soft_body.rs](../../../crates/mps-core/src/rapier/soft_body.rs)、`soft_data.rs`、`soft_pipeline.rs`、`soft_upstream.rs` |
| 粒子、流体、颗粒、分子 | `particle_pipeline.rs`、`fluid.rs`、`fluid_sph.rs`、`granular.rs`、`molecular.rs`、`neural.rs` |
| 破坏与灾害 | `fracture.rs`、`fracture_mesh.rs`、`disasters.rs`、`volcano.rs`、`tyndall_scene.rs`、`terrain_gravity.rs` |
| 体素与地形 | `voxel.rs`、`minecraft.rs` |
| 公式层适配器 | `aerodynamics.rs`、`balloon.rs`、`spaceflight.rs`、`cross_validate.rs`、`emag.rs`、`matmech.rs`、`nucphys.rs`、`plasma_ffi.rs`、`qphys.rs`、`rel.rs`、`thermo.rs`、`astrocalc.rs`、`acoustics_ffi.rs`、`trajectory.rs` |
| 数据面 | [shared_arena/mod.rs](../../../crates/mps-core/src/rapier/shared_arena/mod.rs)（含 `payload.rs`）、[ingress.rs](../../../crates/mps-core/src/rapier/ingress.rs)、`gpu.rs` |
| FFI 基础设施 | [ffi/mod.rs](../../../crates/mps-core/src/rapier/ffi/mod.rs)（`ffi_scalar`）、`ffi/force_queue.rs`、[error.rs](../../../crates/mps-core/src/rapier/error.rs) |

大到应该 grep 而不是通读的：`soft_body.rs`（6,079）、`world.rs`（3,874）、`events.rs`（3,507）、`collider.rs`（2,598）、`rigid_body.rs`（2,120）、`voxel.rs`（2,118）、`soft_pipeline.rs`（2,117）、`soft_data.rs`（2,106）。

## 不能破坏

- 每个入口都是 `#[unsafe(no_mangle)] pub extern "C"`，函数体整体包在 `ffi_guard` 里（那 ~180 个标量辅助函数用 `ffi_scalar`）。panic 必须能 unwind。
- **新类型**必须加进 [cbindgen.toml](../../../crates/mps-core/cbindgen.toml) 的 `[export] include`，否则头文件会静默漏掉它；`[export] exclude` 负责把只属于 Rust 的类型挡在外面。函数会自动导出。
- **feature 门控的导出**要在两处同时登记并被交叉检查：cbindgen 的 `after_includes` 和 [mps-test/build.rs](../../../crates/mps-test/build.rs) 的 `FEATURE_GATED`。
- 求解器类型不得跨 ABI；句柄必须保持不透明。

## 怎么验证

`crates/mps-test/src/rapier/`（83 个文件，最大的镜像），加上 [mps-test/build.rs](../../../crates/mps-test/build.rs) 的链接期符号守卫。见 [mps-test](../test/mps-test.md)。

## 怎么改

1. 在负责该领域的 `rapier/<domain>.rs` 里加入口；先校验指针与长度，再读数据。
2. 函数体包 `ffi_guard`，错误码经 [error.rs](../../../crates/mps-core/src/rapier/error.rs) 上报。
3. 新类型 → cbindgen `[export] include`；新的门控导出 → 上面那两处清单。
4. 补 JNI 镜像（[mps-jni](../host/mps-jni.md)）和镜像测试。
5. `cargo run -p xtask -- verify`：`headers`、`headers-cc`、`abi-audit` 三步专门抓这类问题。
