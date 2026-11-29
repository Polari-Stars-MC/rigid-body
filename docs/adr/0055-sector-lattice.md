# 0055 — 星域是 i128 均匀区块格点，跨语言走 16 字节大端补码

> **2026-11-29 注记（[ADR-0056](0056-universe-domain-lattice.md)）：星域的层级序号从
> 2 变成 3**（中间插入了「宇宙域」）。星域本身的格点/编码/精确性一位未变；变的
> 只是它在新 8 级链里的位置。

## 背景

[ADR-0054](0054-cosmos-frame-hierarchy.md) 定下了层级「宇宙 → 星系 → 星域 → 标定点 →
恒星 → 行星 → 卫星」，但星域那一级的**坐标怎么定**留了个口子：实现上它当时只是一个
普通的 `FrameLevel::Sector` 帧，原点由调用方随便给。

这在星系尺度上不够。一个星系里 `1e5` 个星域，用浮点偏移描述它们会带来两个问题：

1. **归属抖动**：`floor(x / edge)` 用浮点除法时，边界附近的天体可能因为一次舍入
   在相邻两个星域之间来回跳。跳一次就是坐标系换一次，轨迹会莫名拐一下。
2. **间距不匀**：原点若是任意浮点值，相邻星域间距就只是「约等于边长」。跨星域
   换算的误差随位置漂移，无法给出统一的上界。

另外星域在语义上是**区块**（chunk）：一块空间里的所有实体共用同一个索引，宿主按
区块加载/卸载、按区块做 LOD。所以它需要在**每个体上被记录下来**，而不是只活在帧图
里。

## 决定

### 1. 星域索引是 `i128`，格点**均匀**

```rust
pub struct SectorIndex { pub x: i128, pub y: i128, pub z: i128 }   // i128 体系
pub struct SectorLattice { edge_exp: u32 }                          // 边长 = 2^edge_exp
```

「均匀」是硬约束：**所有星域边长相同，且是 2 的幂**。默认 `2^53 m ≈ 0.95 ly`。

不用自适应细分（八叉树）虽然能省空星域的空间，但它让「星域边长」变成每个节点的
属性，于是相邻换算要逐级查表、`edge` 不再是常数、录制还要存整棵树才能重演。均匀格
点把这些全部消掉：**一张常数表 + 一个整数索引**。空星域占索引空间——而 i128 不要钱。

### 2. 三条精确性（可证明，不是「误差可忽略」）

| 操作 | 实现 | 为什么精确 |
| --- | --- | --- |
| **归属** | `floor(x / edge)` | `x / 2^k` 只动指数、不动尾数 → 无舍入 → `floor` 给出唯一整数 |
| **原点** | `index as f64 * edge` | `|index| ≤ 2^52` 时整数→浮点精确；乘 2 的幂是精确缩放 |
| **相邻换算** | 一次加减 | 相邻原点之差**恒等于** `edge`（精确），差值运算不引入新误差 |

三条都由守门测试按 `to_bits` 逐位钉住。

### 3. 为什么是 `i128` 而不是 `i64`

`i64` 的上界在**邻域运算**上不够：`index + 1`、`origin + edge` 在边界会**静默回绕**
（越界星域变成对侧星域）。`i128` 让索引空间大到不可能被真实场景触及，`+1`/`-1`
永不回绕。

必须区分两件事：

| | 是什么 | 值 |
| --- | --- | --- |
| **类型范围** | `i128` 能表达多大 | 约 `1.7e38` |
| **精确半径** | 原点还能被 f64 **精确**表示 | `2^52`（`MAX_SECTOR_INDEX`） |

后者是 f64 的性质，**不是**索引类型的性质。`i128` 不提升精确半径：越过 `2^52` 的
索引仍被 `origin_of` / `add_sector` 拒绝（`SectorIndexOutOfRange` /
`COSMOS_FRAME_SECTOR_OUT_OF_RANGE = 1010`）。拒绝比返回近似原点好——近似之后
「相邻间距恒等于边长」就不再成立。

### 4. 跨语言：每分量 16 字节大端二进制补码

索引在 FFI / JNI / arena 里都是 **48 字节**（3 × 16，`SECTOR_INDEX_BYTES`）。
这个形状是刻意选的——它与 Java 标准库直接对齐：

```text
Rust:  i128::to_be_bytes()          → 16 字节大端补码
Java:  new BigInteger(bytes)        → 同一个整数        （读，零适配）
Java:  v.toByteArray() → 补齐/截断   → 同一个整数        （写，需一步规范化）
```

两端不需要任何字节序/符号位约定，因为 `BigInteger(byte[])` 吃的就是大端二进制补码。

唯一的坑在**写**方向：`BigInteger.toByteArray()` 返回**最小长度**——最高位为 1 时
会多出一个 `0x00` 符号字节（17 字节），小数值只有 1 字节。所以 Java 侧必须先
`toFixed16`（按符号补 `0x00`/`0xFF` 再截断）。这个函数在 fixture 里，
`crates/mps-test/java/.../MPSNative.java`。

### 5. 原点由格点算出，**不能**由调用方指定

`FrameGraph::add_sector(galaxy, lattice, index)` 是星域的唯一合法建法。它自己算
`origin = index × 2^edge_exp`，不接受自由偏移。

允许自由偏移就等于把上面三条精确性全部丢掉，而且丢得**没有症状**：图照样能建、
坐标照样能换算，只是边界开始抖动。这类错误事后几乎不可能定位，所以拦在建图时。

帧里存了**索引 + `edge_exp` 两者**（`Frame::sector() -> Option<(SectorIndex, u32)>`），
于是星域帧**自描述**：回放/校验不必去问外部「这个星域用多大的格」，也不会因为换了
格参数而静默错位。

### 6. **按区块记录**：arena 每个体槽带区块索引

这是「星域是区块」的落地。arena body 槽从 96 字节扩到 **160**（`ARENA_VERSION`
1 → 2）：

```text
  0..96    原有：handle / pos3 / vel3 / angvel3 / body_type / sleeping / user_data
 96..144   星域区块索引（3 × 16 字节大端补码）
144..148   edge_exp (u32)；u32::MAX = 不在任何区块内
148..160   保留（对齐）
```

宿主映射 `ByteBuffer` 后，`new BigInteger(byte[16])` 直接读出区块索引——零解码。

记的是**最近的星域祖先**，不是体自己的帧：一个体可能住在行星帧里（比星域深得多），
而宿主加载/卸载要的是「这块空间」。`CosmosWorld::enclosing_sector` 沿父链向上找第一个
星域帧。

### 7. 局部坐标是 `[0, edge)` 的小量

`local = galaxy − origin(index)`，每轴落在 `[0, edge)`。这保证星域内坐标是本级小量
——相对精度是 `1e-16 × edge` 而不是 `1e-16 × 星系尺度`。负坐标的语义是 `floor`
（向下取整）而不是向零截断：`-1 m` 属于 `-1` 号星域。这条有测试钉住，因为写错会让
负半轴的分域整体偏一格。

## 后果

- **星域可以枚举、可以精确比较**：`sector_of(galaxy_local)` 是幂等的纯函数（连查
  一万次结果不变），这是「均匀分配星域」的可执行含义。
- **相邻星域换算是逐位精确的**：`position_in` 只做一次加减，往返 `to_bits` 相同。
- **默认路径零影响**：不建星域帧的世界完全不受影响（`sector_of` 返回 `None`，
  槽里 `edge_exp = u32::MAX`）。
- 新增 C ABI 6 个入口 + 1 个状态码：

  | 入口 | 作用 |
  | --- | --- |
  | `cosmos_frame_add_sector` | 按 48 字节索引建星域帧（原点由格点算） |
  | `cosmos_frame_sector_out` | 读索引（48 字节）+ 边长指数 |
  | `cosmos_world_sector_of` | 星系坐标 → 区块索引（精确 floor 划分） |
  | `cosmos_sector_max_index_out` | 精确半径 `2^52`（16 字节） |
  | `cosmos_sector_component_bytes` / `cosmos_sector_index_bytes` | 16 / 48 |
  | `COSMOS_FRAME_SECTOR_OUT_OF_RANGE = 1010` | 索引越 `2^52` |

- **arena 布局变更**：`ARENA_VERSION` 1 → 2，`BODY_SLOT_STRIDE` 96 → 160。Java 侧
  必须按新版本重编布局（`COSMOS_ARENA_VERSION` 会挡住旧映射）。
- 已知未覆盖：
  - ~~**录制尚未记录区块**~~ —— **已实现**（v4）。scope 段从 12 槽扩到 16，尾部
    4 槽是 `edge_exp + 1` 与 `i128` 索引三元组。为什么 `i128` 能安全放进 f64 槽：
    精确半径 `2^52` 以内 f64 逐位精确，越界索引在 `add_sector` 就被拒了，进不到
    录制。回放侧 `set_sector` 把身份写回去——这一步做不到的话动力学仍然逐位一致
    （原点被精确拷贝），**不会有任何数值测试变红**，所以它有自己的守门测试
    （`sector_chunk_metadata_survives_the_recording_roundtrip`）。
  - 顺带修正了 v3+ 的一个格式歧义：空段原本整体省略，解码器无法区分「事件计数」
    与「scope 计数」。现在 v3+ 帧**总是**写事件计数字段（`0` 也写）。

## v4 的格式变更

| | v3 | v4 |
| --- | --- | --- |
| scope 槽数 | 12 | **16** |
| magic | `MPSDR03` | `MPSDR04`（任一线程带区块时） |
| 事件段计数 | 空则省略 | **总是写**（v3+ 帧） |

区块标记用「槽 12 非零」判定，不另存 bool：判据和内容同源，不会出现「标记说 v4
但槽是空的」。

## 相关代码

- `crates/mps-cosmos/src/sector.rs`（`SectorIndex` / `SectorLattice` /
  `MAX_SECTOR_INDEX` / `SECTOR_INDEX_BYTES` / `to_bytes` / `from_bytes`）
- `crates/mps-cosmos/src/frames.rs`（`Frame::sector`、
  `FrameGraph::add_sector` / `sector_of`、`FrameError::SectorIndexOutOfRange`）
- `crates/mps-cosmos/src/arena.rs`（`ARENA_VERSION = 2`、
  `BODY_SLOT_STRIDE = 160`、`OFF_BODY_SECTOR_INDEX`、`flush_all_bodies_with_sectors`）
- `crates/mps-cosmos/src/world.rs`（`enclosing_sector`）
- `crates/mps-cosmos/src/ffi.rs`（6 个新入口）
- `crates/mps-jni/src/helper.rs`（`jbytearray_set`）
- `crates/mps-test/src/cosmos/sector.rs`（14 条：边长/归属/原点/往返/字节/类型范围）
- `crates/mps-test/src/cosmos/frames.rs`（3 条：格点建帧/归属一致/相邻换算逐位）
- `crates/mps-test/src/cosmos/arena.rs`（`arena_body_slot_records_the_sector_chunk`）
- `crates/mps-core/src/rapier/debug_recording.rs`（`RECORDING_MAGIC_V4`、
  `SCOPE_SLOTS = 16`、`debug_recording_push_frame_sector`、
  `CapturedFrame::event_section_slots`）
- `crates/mps-cosmos/src/frame_replay.rs`（`decode_sector_fields`、
  `ReplayTarget::set_sector`）
- [ADR-0052](0052-recording-v3-frame-scope.md)（录制格式）、
  [ADR-0053](0053-frame-replay-driver.md)（回放器）、
  [ADR-0054](0054-cosmos-frame-hierarchy.md)（层级与 NCA）、
  [ADR-0049](0049-reference-frame-graph.md)（帧图）、
  [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）