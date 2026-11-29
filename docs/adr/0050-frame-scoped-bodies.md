# 0050 — 帧作用域：帧内坐标是权威值，`translation` 只是缓存视图

## 背景

[ADR-0049](0049-reference-frame-graph.md) 给了参考系图，但那张图里**没有任何体**：
`FrameGraph` 是纯数学，`CosmosWorld` 不认识它。于是「多尺度共存」只证明到
「换算能算准」，没证明「动力学能在帧里跑」。

本 ADR 补上那一半，并回答一个必须先答的问题：**如果帧内坐标和
`translation` 不一致，谁的权威？**

## 决定

### 1. 双份状态，权威在帧内

```text
权威：  (frame_id, 帧内坐标)              ← 小量，全尺度上 ~1e-16 相对精度
缓存：  rigid_body.translation            ← 根帧坐标，供给 arena / 查询 / 宿主
```

`translation` 保留根帧坐标是**刻意的**：arena 的 96 B 槽、无线电反射体、
洛希/希尔半径、`recenter` 全部按根帧读它。改成帧内坐标会让这些地方**静默**
算错——它们各自以为自己在读世界坐标。

同步方向是**单向**的：帧内 → 根帧（`sync_framed_root_views`、每子步写回）。
宿主直接改 `translation` 不会反向更新帧内坐标——那样帧内坐标就成了二等人，
而这正是要避免的。

### 2. 力律方向：降源，不抬探针

这是本轮唯一一处**必须在实现里做对，否则一切归零**的细节。

帧内坐标是小量（`7e6 m`），源是根帧坐标（`1e26 m`）。两者要相减，二选一：

| 方向 | 算术 | 结果 |
| --- | --- | --- |
| 抬探针到根帧 | `1e26 + 7e6 == 1e26`（ulp `2.2e10 m`）→ 再减源 | **0，引力消失** |
| 降源到帧内 | `1e26 − 1e26 = 0` → 与 `7e6` 相减 | 全程小量，精确 |

所以 `AccelContext::frame_origin` 的语义是「**探针所在帧的原点在根帧里的位移**」，
力律用它把 `CelestialSource::position`、`source_pos_gm` 表、`sun_position` 一起
降到帧内（`AccelContext::localize` / `CelestialSource::offset_to_localized`）。

这与 ADR-0049 里「跨帧换算走最近公共祖先、不绕根」是同一条算术理由，只是那
条讲坐标系，这条讲力律。

`frame_origin` 为零时全部走短路（`Offset::is_zero`），与改动前**逐位一致**。
零位移短路不是优化而是正确性：`-0.0 + 0.0 = +0.0`，加了就会破位一致。

### 3. 只有无旋转帧能承载动力学

> **2026-11-29 更新：本条已被 [ADR-0051](0051-rotating-frame-dynamics.md) 取代。**
> 旋转帧现在**可以**承载动力学：科氏力 `−2ω×v` 与离心力 `−ω×(ω×r)` 已经实现
> （`frame_scope::rotational_inertial_acceleration`），在力律的加速度评估之后叠加。
> `assign` 不再因「帧带姿态」而拒绝；改为拒绝**嵌套转动**（祖先也在转），因为那
> 需要逐跳坐标变换。`COSMOS_FRAME_ROTATING`（`1002`）保留但语义收窄，新码是
> `COSMOS_FRAME_NESTED_ROTATION`（`1008`）。
>
> 下面这段保留为历史记录——它准确描述了 ADR-0050 落地时的取舍。

旋转帧里的动力学需要科氏力 `-2ω × v` 与离心力 `-ω × (ω × r)`。本阶段都没实现，
所以「把体放进旋转帧」= 静默少算两个惯性力。`assign` 直接拒绝
（`COSMOS_FRAME_ROTATING`）。

旋转帧仍可用于**换算**（`FrameGraph::position_in`），ADR-0049 的链式变换测试
覆盖了那条路。

### 4. 只有三种积分模式能承载

| 模式 | 能否 | 原因 |
| --- | --- | --- |
| `Verlet` / `Yoshida4` / `ForestRuth8` | ✅ | 位置/速度由显式积子直接推进，帧内坐标有地方放 |
| `RapierForce` | ❌ | 积分发生在 `translation`（根帧）里，帧内精度无处安放 |
| `*Kahan` | ❌ | 累加态按根帧槽号存，重锚语义与帧内坐标冲突 |

拒绝而不是降级（`COSMOS_FRAME_UNSUPPORTED_MODE`）：降级会让宿主以为自己在用
帧内精度，实际在用根帧精度。

### 5. 跨帧不做接触

rapier 的接触求解器按根帧坐标配对，跨帧接触需要在接触时刻做坐标变换，它做不到。
所以带帧体的 collider 分到「每帧一组」的碰撞组，与其它帧互不作用。

这条比 ADR-0049 的 `can_interact`（祖先关系）**更严**：层级闸门允许祖先/后代帧
相互作用（远场引力需要），但接触只在同帧成立。

分组位取 `1 + frame_index % 31`，**刻意避开 bit 0**：`Group::GROUP_1` 是不带帧体
的默认 membership，占了它会让「不带帧体 ↔ frame 0 体」因默认 filter = `ALL`
而通过双向测试——等于给跨帧接触漏一个后门。守门测试钉住了这一点。

cosmos 当前不创建 collider，所以这一步今天是空实现；钩子先就位。

### 6. `recenter` 挪坐标系，不动动力学

帧内坐标是权威值，是**小量**，世界平移不该动它。平移落在帧原点上：

```text
recenter(offset) = 全体 translation += offset  ∧  所有帧的 origin += offset
```

两步都只是加减 `offset`，顺序无关，帧内坐标一位不变。守门测试
`recenter_moves_frames_not_frame_local_state` 逐位钉住。

## 后果

- **默认路径零变化**：`frames.is_active() == false` 时所有热路径走与改动前
  逐位相同的分支（`collect_dynamic_tasks` 的 `is_framed` 过滤、`frame_origin`
  的零短路、`advance_framed_bodies` 的早退）。守门测试
  `empty_frame_scope_is_bit_identical_to_no_frame_scope` 用两条独立世界跑
  60 步逐位比对，其中一条建了帧图但一个体都不划。
- **多尺度动力学真的能跑**：`1e26 m` 处的飞船 60 步走出 452 km，帧内坐标全程
  小量；同一条轨迹与「把问题搬到原点附近用根帧算」**逐位相同**。
- 新增 C ABI 9 个入口（`cosmos_frame_add_root` / `cosmos_frame_add_child` /
  `cosmos_body_assign_frame_local` / `cosmos_body_detach_frame` /
  `cosmos_body_frame_local_out` / `cosmos_body_frame_id` /
  `cosmos_world_framed_body_count` / `cosmos_world_frame_count` /
  `cosmos_separation_between_bodies`），一组新状态码 `COSMOS_FRAME_*`
  （`1001..1007`，带前缀避免污染宿主预处理器），以及 JNI 同名驼峰绑定 +
  新 fixture `cosmos-reference-frame`。
- **`cosmos_body_assign_frame`（从根帧反推帧内坐标）的适用面很窄**：它要求根帧
  坐标本来就存得下帧内坐标。`1e26` 处不满足，必须用
  `cosmos_body_assign_frame_local`。这个分叉写进了两个入口的文档——不写清就会
  出现「划了帧但坐标是 0」的静默错误。
- 已知未覆盖：
  - ~~旋转帧动力学（科氏/离心）~~ —— **已由 [ADR-0051](0051-rotating-frame-dynamics.md)
    实现**（一级转动；嵌套转动仍拒绝）；
  - `*Kahan` 模式下的帧内累加态——需要给累加态加帧 ID，与
    `kahan_state` 的槽号索引方案冲突；
  - collider 的帧分组只有钩子没有消费者（cosmos 不建 collider）；
  - 块内并行推进带帧体：当前串行（`advance_framed_bodies` 是 `for` 循环，
    不是 `par_iter`）。多尺度场景的带帧体通常是个位数，暂时不值得并行化。

## 相关代码

- `crates/mps-cosmos/src/frame_scope.rs`（`FrameScope` / `FrameLocalState`，新模块）
- `crates/mps-cosmos/src/frames.rs`（`FrameId::from_index`、`origin_in_root`、
  `translate_all`、`FrameError::RotatingFrameNotSupported` /
  `UnsupportedIntegrationMode`）
- `crates/mps-cosmos/src/world.rs`（`assign_frame` / `assign_frame_local` /
  `detach_frame` / `sync_framed_root_views` / `advance_framed_bodies`，
  `recenter` 的帧原点平移）
- `crates/mps-cosmos/src/integrator.rs`（`AccelContext::frame_origin` /
  `localize` / `localize_vector`、`verlet_advance` 抽出的纯函数）
- `crates/mps-cosmos/src/gravity.rs`（`CelestialSource::offset_to_localized`）
- `crates/mps-cosmos/src/ffi.rs`（9 个新入口 + `COSMOS_FRAME_*`）
- `crates/mps-test/src/cosmos/frame_scope.rs`（11 条守门）
- `crates/mps-test/src/cosmos/ffi.rs`（3 条 ABI 契约测试）
- `crates/mps-test/java/cosmos-reference-frame/`（端到端 JNI fixture）
- [ADR-0049](0049-reference-frame-graph.md)（参考系图）、
  [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只接收位移）