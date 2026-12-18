# mps-cosmos — 太空世界与 `cosmos_*` C ABI

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-cosmos.md](../../agent-map/cosmos/mps-cosmos.md) · **相邻** [mps-formula](../formula/mps-formula.md)、[mps-arena](../arena/mps-arena.md)、[mps-core](../core/mps-core.md)

**负责** 太空仿真与全部 `cosmos_*` 入口：34k 行、156 个 C 导出、[cosmos.h](../../../crates/mps-cosmos/include/cosmos.h)。**依赖** formula、arena、`rapier3d-f64`，**绝不**依赖 `mps-core`。

**入口** [lib.rs](../../../crates/mps-cosmos/src/lib.rs) —— 33 个顶层模块，外加 `frames/`、`flight/`、`perturbation/`。C 接口是一个文件：[ffi.rs](../../../crates/mps-cosmos/src/ffi.rs)（6.9k 行，不在镜像规则内——直接 grep）。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 世界与 `step` | [world.rs](../../../crates/mps-cosmos/src/world.rs) |
| 八级框架图 | [frames/mod.rs](../../../crates/mps-cosmos/src/frames/mod.rs)、[level.rs](../../../crates/mps-cosmos/src/frames/level.rs)、`frames/graph/`（`create` / `edit` / `query` / `transform` / `validate`） |
| 跨帧换算与分离 | [frames/graph/transform.rs](../../../crates/mps-cosmos/src/frames/graph/transform.rs) |
| `Position` / `Offset` | [offset.rs](../../../crates/mps-cosmos/src/offset.rs) |
| 宇宙域、星系扇区 | [domain.rs](../../../crates/mps-cosmos/src/domain.rs)、[sector.rs](../../../crates/mps-cosmos/src/sector.rs)、`domain_registry.rs` |
| 一个刚体属于哪个框架 | [frame_scope.rs](../../../crates/mps-cosmos/src/frame_scope.rs) |
| 一个刚体"是什么" | [body_role.rs](../../../crates/mps-cosmos/src/body_role.rs) |
| 引力、n 体源 | [gravity.rs](../../../crates/mps-cosmos/src/gravity.rs) |
| 大气阻力、太阳光压、太阳风、动力学摩擦 | [perturbation/mod.rs](../../../crates/mps-cosmos/src/perturbation/mod.rs) |
| 六种轨道积分器 | [integrator.rs](../../../crates/mps-cosmos/src/integrator.rs) |
| 轨道辅助与诊断 | [orbit.rs](../../../crates/mps-cosmos/src/orbit.rs)、[orbit_diagnostics.rs](../../../crates/mps-cosmos/src/orbit_diagnostics.rs) |
| 存档 / 读档 | [world_store.rs](../../../crates/mps-cosmos/src/world_store.rs)（v9）、[domain_store.rs](../../../crates/mps-cosmos/src/domain_store.rs)（v7）、[storage.rs](../../../crates/mps-cosmos/src/storage.rs)、[frame_replay.rs](../../../crates/mps-cosmos/src/frame_replay.rs) |
| cosmos 仲裁区载荷 | [arena.rs](../../../crates/mps-cosmos/src/arena.rs)——协议本体在 [mps-arena](../arena/mps-arena.md) |
| 星际通信传播 | [radio.rs](../../../crates/mps-cosmos/src/radio.rs) |
| 旋翼飞行 | [flight/mod.rs](../../../crates/mps-cosmos/src/flight/mod.rs)（`dynamics` / `trim` / `stability` / `controller`） |
| 航天器分系统步骤 | 那些小的 `body_*.rs`（blast、rcs、reentry、ring、separation、slosh、center），每个都会写清它拒绝做什么 |
| 内容：小行星带、星系、恒星系统 | [belt.rs](../../../crates/mps-cosmos/src/belt.rs)、`galaxy.rs`、[solar_system.rs](../../../crates/mps-cosmos/src/solar_system.rs)、[star_system.rs](../../../crates/mps-cosmos/src/star_system.rs)、`exoplanets.rs` |

大到该 grep 的：`ffi.rs`（6,939）、`world.rs`（6,688）、`world_store.rs`（2,428）。

## 不能破坏

- **帧内坐标是权威**，`translation` 只是根帧缓存视图。力定律只消费 `Offset`，跨帧分离走最近公共祖先。
- **整数格点优先**：兄弟扇区在 `i128` 里相减，兄弟域在形成 `Offset` **之前**用 `BigInt` 相消。域的线格式是 96 字节，超宽索引一律拒绝、绝不截断。`MAX_FRAME_DEPTH == 7`。
- **带框架的刚体不能走 `RapierForce`**，且只支持一层旋转框架。两者都是明确拒绝，不是近似。
- **没有碰撞体 API**：`CosmosWorld` 里的 `ColliderSet` 只是 `PhysicsPipeline` 的要求；跨帧接触是预留钩子，不是功能。

## 怎么验证

`crates/mps-test/src/cosmos/` —— 51 个文件；`frames.rs`、`world.rs`、`ffi.rs`、`world_store.rs`、`integrator.rs` 是大的那几个。刻意拒绝的路径与错误码列在 [cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md)；未收敛的精度边界在 [POA.md](../../POA.md)。

## 怎么改

1. 模型改动放进独立模块，`//!` 头写清误差模型与适用范围。
2. 新增 `cosmos_*` 入口写在 [ffi.rs](../../../crates/mps-cosmos/src/ffi.rs)：只增不改、`cosmos_` 前缀、整体包 `ffi_guard`，镜像测试放 `mps-test/src/cosmos/ffi.rs`。
3. 存档改动要升 `WORLD_ARCHIVE_VERSION` 或 `DOMAIN_ARCHIVE_VERSION`，并保留 `MIN_VERSION` 读取路径；未知版本应当被拒绝。
4. 跑该 crate 的镜像，再跑门禁。
