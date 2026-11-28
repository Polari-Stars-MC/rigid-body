# rapier/world.rs

## 作用
物理世界核心 `PhysicsWorld` 与全部 `world_*` C ABI 入口。封装 Rapier3d 的 `PhysicsPipeline`、`IslandManager`、`BroadPhaseBvh`、`NarrowPhase`、刚体/碰撞体集合、关节集合、CCD 求解器,内嵌 `FrameWorkBuffers`(每帧可复用的 scratch)以避免分步堆分配。通过 `world_step` 推进物理仿真,并维护力法注册表/共享竞技场/相对力映射等扩展状态。

## 关键导出
- `PhysicsWorld` — 主物理世界结构,持有 pipeline、积分参数、岛屿/广相/窄相/关节/CCD、hooks、事件处理器与力注册表。
- `FrameWorkBufferspub(crate)` — 每帧复用的 scratch(body_log、friction_work、pending_forces、arena_idx_map 等)。
- `extern "C"` 入口(43 项,以 [CAPABILITY_MAP.md](../CAPABILITY_MAP.md) 为准):`world_create/destroy/step`、`world_set/get_integration_parameters`、`world_set/get_gravity(_out)`、`world_get_rigid_body/collider_set_size`、`world_dynamic/body_snapshot(_count)`、`world_update_body_poses/velocities`、`world_get_force_registry_(typed_)count`、`world_create/destroy_shared_arena`、`world_get_shared_arena_address/size`、`world_reset_shared_arena_events`、`world_set/get/remove_relative_force_*`、`world_set/get_relative_force_enabled`、`world_auto_recenter`。
- `world_auto_recenter` — 浮动原点重定位：枢轴刚体离原点超过阈值时，把全体刚体位姿（及独立碰撞体）平移 `-pivot`，速度/重力不动，刚体中心 BVH 失效。世界含软体/流体/颗粒或录制中时返回 `ERR_UNSUPPORTED`，不做半平移。见 `PhysicsWorld::recenter` / `recenter_blockers` 与 [ADR-0046](../adr/0046-lossless-precision-stages.md) §2。JNI 侧是 `MPSNative.worldAutoRecenter(world, pivot, threshold, outOffset)`。
- `ForceLawHandleRaw`(type alias)。
- `PhysicsWorld::newprintln` (crate 内)构造函数。

## `query_lock` 的持有规则

`PhysicsWorld::query_lock` 是「一步/一次世界变更」与「并发只读查询」之间的读写锁。`world_step` 全程持写锁；所有查询类入口（`world_get_*_set_size`、`world_*_snapshot`、`bounds`、`query`、`voxel` 的只读面、`world_get_region_body_count`、`world_domain_body_count` 等）持读锁。

**所有会改动世界状态的入口都必须持写锁**，包括 region / domain 一族：`world_set_region_active`、`world_set_region_priority`、`world_set_region_step_interval`、`world_wake_region`（转发到前者）、`rigid_body_set_simulation_domain`、`world_set_domain_active`。这条曾经漏过：`world_set_region_active` 原先没有取锁，而它经 `apply_region_state` 会写 body 的休眠状态、读 `narrow_phase` 与 `body_spatial_index`，于是能和 `world_step` 及其他 region 查询并发跑。症状是间歇性的 `STATUS_HEAP_CORRUPTION`（Windows `0xC0000374`）——JNI `collision-mode` fixture 用 4 个线程并发调 `worldSetRegionActive` + `worldStep`，5 次里崩 1 次；补锁后连跑 20 次全绿。

需要 `&mut world.inner` 的入口要用裸指针取锁（`world_step`、`joints.rs` 里已有同样写法），否则 `RwLockWriteGuard` 会把 `world.inner` 借到作用域末尾：

```rust
let query_lock = &world.inner.query_lock as *const parking_lot::RwLock<()>;
let _query_lock = unsafe { (&*query_lock).write() };
```

## 依赖
- 外部 crate:`rapier3d`(prelude 物理类型)、`std::sync::Arc`、`dashmap::DashMap`(feature `relative-force`)、`smallvec`。
- 本 crate 子模块:`crate::rapier::error`(ffi_guard/set_error/常量)、`crate::rapier::ffi`(WorldHandle、Vec3、Quat、句柄打包辅助等)、`crate::rapier::forces`(BodyForceLog/ForceFacade/ForceRegistry)、`crate::rapier::events`(CallbackPhysicsHooks/PendingForce)、`crate::rapier::shared_arena`(SharedPhysicsArena)。
