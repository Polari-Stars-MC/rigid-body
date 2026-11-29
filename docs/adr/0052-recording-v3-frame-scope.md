# 0052 — 录制 v3：把「权威状态」而不是「缓存视图」写进回放

> **2026-11-29 更新：v3 已扩到 v4。** [ADR-0055](0055-sector-lattice.md) 把星域定为
> i128 均匀区块后，区块身份必须进录制，于是 scope 段从 12 槽扩到 **16**、
> magic 加 `MPSDR04`；同时修正了一个格式歧义——v3+ 帧的空段原本整体省略，
> 解码器无法区分「事件计数」与「scope 计数」，现在 **v3+ 帧总是写事件计数字段**
> （`0` 也写）。本条描述的 v3 布局仍成立（前 12 槽不变），v4 只是在尾部加了区块
> 元数据。详见 [ADR-0055 §v4](0055-sector-lattice.md)。

## 背景

[ADR-0050](0050-frame-scoped-bodies.md) 与 [ADR-0051](0051-rotating-frame-dynamics.md)
给 cosmos 加了两个新的**权威**状态：

1. 每个带帧体的 `(frame_id, 帧内坐标, 帧内速度)`；
2. 每帧的 `(origin, rotation, angular_velocity)`。

它们都不在 `translation` 里——后者按 ADR-0050 只是**缓存视图**，是前者的纯函数。
于是 [debug_recording](0050-frame-scoped-bodies.md) 的既有格式（v1：13 lane；
v2：+ 事件段）**装不下**重演所需的状态，而这是它存在的理由：
`crates/mps-test/src/rapier/record_replay.rs` 钉的是「600 步逐位一致」。

修复前有两种错法，都会**静默**：

- 只录 `translation`：重演从根帧坐标重建，`1e26` 处 7e6 的偏移当场消失
  （[ADR-0050](0050-frame-scoped-bodies.md) §2 的算术）；
- 录了帧内坐标但没录帧姿态：同一帧内坐标 + 不同帧姿态给出不同轨迹，重演发散。

所以本条不是「加个字段」，是把**权威状态的边界**写进格式。

## 决定

### 1. v3 = v2 + 一个 frame-scope 段

```text
v1 帧：magic MPSDR01 | body_count | dt | per body (handle + 13 lanes)
v2 帧：v1 + [event_count | per event 5 槽]
v3 帧：body_count | dt | bodies.. | event_count | events..
       | scope_count | scopes.. | attach_count | attaches..
```

> **2026-11-29 修订**：[ADR-0053](0053-frame-replay-driver.md) 落地回放器时发现本条
> 最初的两处设计不足以恢复，已改：
>
> 1. scope 段 11 → **12 槽**（加 `parent_id`，否则还原不了拓扑）；
> 2. 新增 **attach 段**（`handle + frame_id + 帧内坐标 + 帧内速度`），否则「哪个体
>    住在哪一帧」和「帧内权威坐标」都没录下来，恢复时会被 13 lane 的根帧缓存视图
>    带回 `1e26` 处丢位的坑里；
> 3. scope 里的 origin/rotation 改成存**父相对量**，不再存根相对量——根相对量要靠
>    沿链重算，重算不是逐位可逆的（会掉 ulp）。
>
> 下面是修订后的布局。

每个 scope 12 个 f64 槽：

| 槽 | 字段 | cosmos 语义 |
| --- | --- | --- |
| 0 | `scope_id` | `frame_id + 1`（`0` 保留给「无」） |
| 1 | `parent_id` | 父帧 `+1`（`0` = 根）——回放重建**拓扑**用 |
| 2–4 | `origin_x/y/z` | 帧原点**相对父帧**（`Frame::origin`，直接拷贝） |
| 5–8 | `quat_i/j/k/w` | 帧**相对父帧**的姿态（`Frame::rotation`） |
| 9–11 | `omega_x/y/z` | 帧角速度（本帧度量） |

每个 attach 8 个 f64 槽：

| 槽 | 字段 | 语义 |
| --- | --- | --- |
| 0 | `handle` | `f64::from_bits(packed)`，含 `+1` 偏移 |
| 1 | `frame_id` | 所属帧 `+1` |
| 2–4 | `local_x/y/z` | **帧内权威坐标**（不是 `translation` 的根帧视图） |
| 5–7 | `vel_x/y/z` | 帧内速度（不是根帧速度） |

版本靠 magic 低 16 位区分（`..31` / `..32` / `..33`）。三种解码器两两互不误读：

- v1 解码器读到 v2/v3 magic → 不认识，停在 body 表尾；
- v2 解码器读到 v3 magic → 不认识，停在事件段尾；
- v3 解码器读到 v1/v2 → 返回 `NotFrameScopeV3`（**不猜**：那两版没有帧段）。

**「不认识就停」是刻意的**：向前兼容的代价是旧查看器看不到新段，而不是把它
误读成 body。

### 2. `mps-core` 不依赖 `mps-cosmos`：只提供通用容器

[BOUNDARY.md](../BOUNDARY.md) 的依赖方向禁止 `mps-core` 依赖 `mps-cosmos`。
所以 `debug_recording.rs` 只提供**通用**的槽容器与编解码，不 import 任何 cosmos
类型。cosmos 语义由**调用方**按上面的布局填；`mps-cosmos::frame_replay` 按同一份
布局解读（[ADR-0053](0053-frame-replay-driver.md)），两端常量相等由 `mps-test`
的 `slot_counts_match_the_documented_layout` 守住。

这条约束是好的：`mps-core` 的重演格式因此不绑定任何具体世界的坐标模型，将来
`mps-cosmos` 若换坐标方案，格式定义留在通用层不变。

### 3. 分段按帧决定，不是全局开关

任一帧有 scope/attach 条目就打 `MPSDR03`，否则退回 v1/v2。所以：

- **不用帧作用域的世界，录制格式一位不变**（守门测试
  `recording_v1`/`recording_v2`/`recording_v3` 三条同时存在且各自断言 magic）；
- 一个世界里只有部分帧带帧状态（例如中途才划帧）也能正确表达。

`pending_scopes` / `pending_attaches` 在每次 `capture` 时**取走**
（`std::mem::take`），不跨帧泄漏；`debug_recording_clear_frame_scopes` 让调用方
每步先清，避免「历史串成一帧」。

### 4. 新增 C ABI 7 个入口

| 入口 | 作用 |
| --- | --- |
| `debug_recording_clear_frame_scopes` | 清空本帧待写条目（scope + attach） |
| `debug_recording_push_frame_scope` | 追加一个帧（12 个标量参数） |
| `debug_recording_push_frame_attach` | 追加一个带帧体（8 个标量参数） |
| `debug_recording_frame_scope_count` | 本帧待写帧数（诊断） |
| `debug_recording_frame_attach_count` | 本帧待写带帧体数（诊断） |
| `debug_recording_scope_slots` | scope 一条占几槽（12） |
| `debug_recording_attach_slots` | attach 一条占几槽（8） |

全部走 `ffi_guard`；非有限值返回 `ERR_INVALID_ARGUMENT` 且**不入缓冲**（守门测试
`recording_frame_scope_rejects_non_finite`）。

## 后果

- **带帧世界的重演回到了「可证明」**：权威状态全在录制里，`translation` 是它的
  纯函数，所以从同样的录制重演必然给出同样的位姿。
- **不带帧世界零影响**：v1/v2 的既有测试一处未改，全部继续绿。
- 每个帧多 12 个 f64 槽、每个带帧体多 8 个——按宇宙场景的帧数量级（个位数到几十
  个帧，不是每体一个帧）可忽略；真正吃空间的是 body 表。
- 已知未覆盖：
  - **回放器**已由 [ADR-0053](0053-frame-replay-driver.md) 补上（本条只管格式）；
  - `debug_recording_frame`（单帧轮询）的返回布局与导出一致（v3 帧**总是**带
    `event_count` 计数槽，`0` = 无事件），但**不含** magic，调用方要知道这一帧是
    v3 才能按 v3 解——这是既有接口的形状，本条不改签名以免破坏 ABI；
  - Java 侧只加了 JNI 绑定；录制 v3 的编解码由 Rust 侧守门，
    `cosmos-reference-frame` fixture 覆盖帧 API 本身。

## 相关代码

- `crates/mps-core/src/rapier/debug_recording.rs`（`RECORDING_MAGIC_V3`、
  `SCOPE_SLOTS` / `ATTACH_SLOTS`、`pending_scopes` / `pending_attaches`、
  `scope_section_len` / `attach_section_len`、7 个入口、导出/单帧读取的 v3 分支）
- `crates/mps-test/src/rapier/debug_recording.rs`
  （`recording_v3_frame_scope_section_decode`、`recording_frame_scope_rejects_non_finite`）
- `crates/mps-jni/src/lib.rs`（7 个 JNI 绑定）
- [ADR-0050](0050-frame-scoped-bodies.md)（权威状态 vs 缓存视图）、
  [ADR-0051](0051-rotating-frame-dynamics.md)（帧姿态与角速度）、
  [ADR-0053](0053-frame-replay-driver.md)（回放器）、
  [ADR-0006](0006-generated-artifacts.md)（`rigid_body.h` 由 cbindgen 生成）