# 0053 — 回放器：录下来的帧状态必须能**读回去继续跑**

## 背景

[ADR-0052](0052-recording-v3-frame-scope.md) 把帧状态**写进**了录制。写进去不等于
能用：blob 是扁平 `f64` 槽，而 [ADR-0050](0050-frame-scoped-bodies.md) 的权威状态是
`(frame_id, 帧内坐标)` 加每个帧的 `(origin, rotation, angular_velocity)`。

补这一半时撞上三个必须先答的问题。

### 问题 1：v3 原来根本恢复不了

第一版 v3 只有 scope 段（帧表），缺两样东西：

| 缺什么 | 后果 |
| --- | --- |
| **体属于哪一帧** | 知道所有帧的原点，却不知道哪个体住在哪一帧 → 无处安放 |
| **体在帧内的权威坐标** | 只有 13 lane 的 `translation`（根帧缓存视图）→ `1e26` 处 +7e6 被吸收，恢复当场把体挪到帧原点 |

所以 v3 必须扩两处：

1. scope 段加 **`parent_id`**（11 → 12 槽）：光有 `origin_in_root` 能还原动力学，
   但还原不了拓扑，于是 `can_interact` / 嵌套转动检查的行为与原始世界不一致——
   「数字对、行为变」是最难查的一类 bug。
2. 新增 **attach 段**（每项 8 槽）：`handle + frame_id + 帧内坐标(3) + 帧内速度(3)`。

见 [ADR-0052 的更新](0052-recording-v3-frame-scope.md)。

### 问题 2：存「根相对量」会掉 ulp

第一版 scope 存 `origin_in_root` / `rotation_in_root`。恢复时要反推父相对量：

```text
local_rot = parent_rot⁻¹ * rot_in_root
local_org = origin_in_root − parent_origin_in_root
```

**这一步不是逐位可逆的**，而且我还额外做了一次 `quaternion.normalize()`——两者
叠加，恢复出来的转动帧姿态与录制值差几个 ulp，续跑立即分叉（实测在 `frame_replay`
的转动帧测试里当场暴露）。

修法：**存父相对量**（`Frame` 自己的表示），恢复是直接拷贝。`origin_in_root`
本来就由 `FrameGraph` 从父相对量现算，所以两侧算出来的是同一个值。

同时删掉 `normalize()`：录制是无损传输，不是校验器。归一化会改最后几位，而
「从录制恢复」恰恰不能容忍任何偏差。退化四元数（零模/非有限）按**损坏**处理
（`CorruptSlot`），而不是静默退回恒等——后者会让一帧坏数据变成一帧「看似正常」
的错误状态。

### 问题 3：恢复必须是「设状态」，不是「建帧」

第一版 `restore_frame` 对已存在的帧直接 `continue`。于是转动帧停在**旧姿态**上
继续跑：科氏/离心从错误角度出发，不报错，数字慢慢分叉。

修法：三段式，顺序不能换。

```text
1. 校验拓扑  父 id 必须小于子 id、且在表内（伪造/损坏在这里失败，不留半个世界）
2. 建缺失帧  已存在的跳过（回放是「改状态」不是「换世界」）
3. 设状态    所 有帧（含已存在的）origin/rotation/omega 一律设成录制值
```

## 决定

### 1. 回放器在 `mps-cosmos`，容器在 `mps-core`

[BOUNDARY.md](../BOUNDARY.md) 禁止 `mps-core` 依赖 `mps-cosmos`，所以：

| 层 | 职责 |
| --- | --- |
| `mps-core::debug_recording` | 通用容器与编解码（v1/v2/v3），不 import 任何 cosmos 类型 |
| `mps-cosmos::frame_replay` | 按同一份布局解读/重建（`decode_recording` / `restore_frame`） |

两者**共享同一份槽布局**（`SCOPE_SLOTS` / `ATTACH_SLOTS`），由 ADR-0052 定义。
`mps-test` 里有两端常量相等的守门（`slot_counts_match_the_documented_layout`）。

### 2. `ReplayTarget` trait 而不是直接吃 `CosmosWorld`

```rust
pub trait ReplayTarget {
    fn has_frame(&self, frame: FrameId) -> bool;
    fn add_root(&mut self) -> FrameId;
    fn add_child(&mut self, parent: FrameId, origin: Offset) -> Result<FrameId, FrameError>;
    fn set_frame_state(&mut self, frame, origin, rotation, angular_velocity) -> Result<(), FrameError>;
    fn attach(&mut self, packed_handle: u64, frame, position, velocity) -> Result<(), FrameError>;
}
```

好处是回放逻辑可以被纯逻辑测试驱动，不必为了测试给 `CosmosWorld` 加一批只有测试
用的方法。`CosmosWorld` 的实现是本 crate 的一部分（宿主也要用「读档继续跑」）。

### 3. 句柄走 C ABI 的 packed 编码（含 `+1`）

attach 段的 `handle` 槽是 `f64::from_bits(packed)`，`packed` 与
`crate::ffi::pack_handle` 同一编码（`((idx<<32)|gen) + 1`）。`+1` 是整套 ABI 的
约定（裸 0 是失败哨兵）。回放端解回时要减 1，否则整体错位一位——
`frame_replay` 的 `decode_scope` 就漏减过一次，整张帧表移了一位，测试当场抓到。

### 4. 速度用录制的**帧内**值，不读 `b.linvel()`

`assign_frame_local` 从刚体读速度——那是根帧缓存视图，转动帧里与帧内速度差
`ω×r_frame`。回放每恢复一次就注入一次错误。所以 `CosmosWorld::replay_attach` 直接
收录制速度。

## 后果

- **600 步 checkpoint/resume 逐位一致**（守门
  `checkpoint_resume_600_steps_is_bit_identical`）：跑 600 步 → 第 300 步取录制 →
  恢复到新世界 → 再跑 300 步 → 与「一路跑完」的终态逐位比对。任何一步恢复不准都
  会发散。
- **转动帧同样逐位一致**（`rotating_frame_checkpoint_resume_is_bit_identical`）：
  240 步后帧已转过一定角度（测试先断言这点，否则等于没测转动），恢复再跑 240 步。
- **默认路径零影响**：不带帧的世界 v1/v2 录制一位不变；`restore` 只被显式调用。
- 新增 C ABI 5 个入口：`cosmos_frame_scope_slots`、`cosmos_frame_attach_slots`、
  `cosmos_world_export_frame_slots`、`cosmos_world_restore_frame_slots`，以及
  `debug_recording_push_frame_attach` / `debug_recording_attach_slots` /
  `debug_recording_frame_attach_count`（在 `mps-core`）。
- `FrameGraph::set_origin` 为回放新增；`set_rotation` 改为「恒等存 `None`」，让
  `is_rotating()` 继续表示「有没有非平凡姿态」。
- 已知未覆盖：
  - **不重建体**：回放假设调用方已跑同样的场景构建拿到同样的句柄。真正「从零
    重建整个世界」（含 rapier 的 arena 槽位分配）不在本条范围；
  - **多帧序列**：`decode_recording` 能解整段 blob 的每一帧，但 `restore_frame`
    只应用一帧。连续重演需要调用方逐帧驱动（每步恢复一次没有意义，恢复一次再
    续跑才是语义）；
  - **`*Kahan` 模式的帧内累加态**仍不在录制里（基座本就拒绝该模式 + 帧作用域）。

## 相关代码

- `crates/mps-cosmos/src/frame_replay.rs`（`decode_recording` /
  `decode_frame_slots` / `restore_frame` / `restore_from_slots` / `ReplayTarget` /
  `ReplayError`）
- `crates/mps-cosmos/src/world.rs`（`encode_frame_recording` / `replay_attach`）
- `crates/mps-cosmos/src/frames.rs`（`set_origin`、`set_rotation` 的恒等归零）
- `crates/mps-cosmos/src/ffi.rs`（4 个新入口）
- `crates/mps-core/src/rapier/debug_recording.rs`（scope 段加 `parent`、attach 段）
- `crates/mps-test/src/cosmos/frame_replay.rs`（7 条守门）
- `crates/mps-test/src/rapier/debug_recording.rs`（v3 编解码 + 非有限拒绝）
- [ADR-0052](0052-recording-v3-frame-scope.md)（录制格式）、
  [ADR-0051](0051-rotating-frame-dynamics.md)（转动帧）、
  [ADR-0050](0050-frame-scoped-bodies.md)（权威状态）