# 0057 — 宇宙时间戳：让卸载的域能被「补回现在」

## 背景

[ADR-0056](0056-universe-domain-lattice.md) §7 让域能卸载到文件、再读回来。但读回来的
状态是**卸载那一刻**的：域里的恒星还在去年那个位置，而世界已经走到今天。少了时间轴，
「读档」只是一个时间胶囊，不能参与计算。

所以世界需要一个**共同的时间戳**，且它必须进档案。

## 决定

### 1. 时间戳是 `i64` **微秒**，不是 `f64` 秒

```rust
CosmosWorld::timestamp() -> i64            // 微秒
CosmosWorld::set_timestamp(micros: i64)   // 只改标签，不动状态
CosmosWorld::time_seconds() -> f64        // 派生，只给物理计算用
```

**为什么不用 `f64`**：浮点的分辨率随绝对值变差。在 `t ≈ 1e12 s`（约 3 万年）处，
`f64` 的 ulp 已经有 `1.2e-4 s`；再往后连毫秒都表示不准。而时间戳是**档案的一部分**：
它一旦不准，「这个域落后了多少」就永远算不清，补算的账也就平不了。整数刻度不随绝对
时刻损失分辨率。

**为什么是微秒**：`i64` 微秒覆盖约 ±292 000 年——宇宙尺度够用。纳秒只有 ±292 年，
一次银河系模拟的时长就能溢出去；毫秒又在 1 s 步长下白扔 3 位精度。

**代价**：`step(dt)` 的 `dt` 是浮点，累加时每步有一次舍入（≤ 0.5 µs）。但这是**独立、
不累积**的误差，不像浮点累加那样单向漂移；且换算饱和而不是回绕（`micros_from_seconds`
把非有限映射成 0、超范围 clamp 到 `i64::MAX`/`MIN`）。

`step` 只在**真的推进**时走时间：`StepResult::Skipped`（非有限/非正 dt）不消耗时间。
否则「跳过一步」会凭空走秒，档案里的时间与实际演化脱节。

### 2. 档案记下归档时刻

`DomainArchive` 多了 `timestamp: i64`（归档时的 `world.timestamp()`），归档格式升到
**v4**（zigzag 变长，未归档过的 `0` 只占 1 字节）。读档时用**整数减法**算缺口：

```text
gap_micros = world.timestamp() − archive.timestamp     // i64，精确
```

两个 `i64` 相减没有舍入——这正好是缺口最需要精确的地方。

### 3. 读档与补算是**两件事**

| 入口 | 做什么 |
| --- | --- |
| `domain_restore*` | 装回状态 + **报告**缺口（`DomainRestoreReport`），不补算 |
| `domain_restore_and_catch_up*` | 装回 + **补算**到世界现在 |

分开是因为补算**有代价**（要跑物理）。把它藏进「读档」里，宿主会在读一个 3 年前的
存档时被卡住几秒而不知道为什么。

`DomainRestoreReport { archive_micros, world_micros, gap_micros, caught_up,
catch_up_steps }` —— 缺口是**显式数据**，不是注释里的约定。要秒就 `gap_seconds()`，
但**不要**把秒数再存回时间戳。

### 4. 补算 = 受控地跑物理，只动这个域

`domain_catch_up(frame, gap_micros)`：

1. 收集域子树里的体（要推进的）；
2. 把**其余所有动态体**临时冻成 `Fixed`；
3. 把缺口换算成秒（**只此一次**除法），按世界 `dt` 分步 `step`，步数
   `ceil(gap/dt)`，上限 [`MAX_CATCH_UP_STEPS`]（4096）；
4. 解冻；
5. **把世界时钟写回读档时的那个整数刻度**（不是「减去走过的秒数」——那会重新引入
   浮点误差，把补算的总账算偏）。

第 5 步是关键：补算消耗的是**积压**，不是新的现在。域补完之后正好落在
`world.timestamp()` 上，而时钟不该因为「补历史」而前进。

为什么冻结域外的体：「补一个域」顺手把别的域推一遍，等于用一次读档打乱整个世界。
冻结让补算的影响面精确等于这个域。

### 5. 精度：与「一直在线」逐位一致（有测试）

守门测试 `catch_up_matches_an_always_online_world` 建两份**同一个世界**：一份一直
在跑 20 步，一份在 t=5 s 卸载、走到 t=20 s、再读档补算。两者在同一时刻的位置必须
**逐位相同**（`to_bits` 相等）。

能逐位一致的前提：域内体所受的力不依赖被冻结的域外体（测试用单个天体源，力只来自
它）。若域内体与域外体之间有 n-body 互引力，冻结会改变力场，补算结果就**不再**等于
一直在线——这是这条路径的固有限制，写在这里而不是留给使用者去撞。

### 6. 上限与退化

`MAX_CATCH_UP_STEPS = 4096`：缺口很长时步长会被放大（`gap/steps`），精度下降。
这条路径服务的是「离线补齐几小时/几天」；跨月/跨年的传播应当走解析模型（Kepler/
摄动传播），而不是逐 `dt` 硬跑 1e6 步。上限把「慢到不可用」变成「快但粗糙」，并且
补算步数是 report 里的可见字段，宿主能据此判断结果可不可信。

## 后果

- 卸载的域可以**回到现在**，不再是时间胶囊。
- 时间戳随档案走，宿主可以跨进程/跨机器对齐历元；整数刻度下**任何** `i64` 都是
  合法时刻（负值 = 历元之前），没有「非法输入」分支。
- 新增 C ABI 3 个入口：`cosmos_world_time`（`i64`）/ `cosmos_world_set_time`（`i64`）/
  `cosmos_domain_restore_catch_up`（`out_steps: *mut u32`、`out_gap: *mut i64`）。
- 归档格式 v2 → v3（时间戳）→ **v4**（时间戳改 `i64` 微秒）；v2/v3 都未发布过，故
  直接替换、不保留旧解码分支。
- 已知限制：补算与「一直在线」的逐位一致只在**域内体不感受域外力**时成立（见 §5）。

## 相关代码

- `crates/mps-cosmos/src/world.rs`（`timestamp` / `set_timestamp` / `time_seconds` /
  `micros_from_seconds` / `seconds_from_micros` / `domain_catch_up` /
  `domain_restore_and_catch_up_from` / `MAX_CATCH_UP_STEPS`）
- `crates/mps-cosmos/src/domain_store.rs`（`DomainArchive::timestamp: i64`、
  `DomainRestoreReport`、v4 编解码、zigzag）
- `crates/mps-cosmos/src/ffi.rs`（3 个新入口）
- `crates/mps-test/src/cosmos/domain_store.rs`（刻度推进 / 缺口报告 / 补算逐位一致）
- [ADR-0056](0056-universe-domain-lattice.md)（域格点与文件存档）、
  [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）