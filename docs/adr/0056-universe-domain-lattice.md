# 0056 — 宇宙域：BigInt 格点 + 加载/卸载

## 背景

[ADR-0054](0054-cosmos-frame-hierarchy.md) 定的七级链最上面是「宇宙」。但宇宙**理论
无限**——它没有原点、没有边界，所以它不能被当成一个帧来建。[ADR-0055](0055-sector-lattice.md)
的星域格点用 `i128`（`1.7e38` 封顶），那对星系内部够用，对「宇宙有多远」这种没有上界的
问题不够：`i128` 只是「一个很大的数」，不是「无上界」。

所以这一级需要两样东西：

1. **任意精度索引**：第 `10^40` 号域和第 `3` 号域必须是同一类对象，`+1` 永不溢出；
2. **生命周期**：宿主不可能同时把所有域塞进内存和 arena，必须能只加载在视野里的。

## 决定

### 1. 插入新层级 `Domain`，链变 8 级

```text
宇宙(0) → 宇宙域(1) → 星系(2) → 星域(3) → 多星标定点(4) → 恒星(5) → 行星(6) → 卫星(7)
```

**这是破坏性改动**，所以要明说代价：

| 变的东西 | 旧 → 新 |
| --- | --- |
| `COSMOS_LEVEL_*` | `0..=6` → `0..=7`（星系 1→2、星域 2→3、标定点 3→4、恒星 4→5、行星 5→6、卫星 6→7） |
| `MAX_FRAME_DEPTH` | 6 → 7（由层级表长度算出，不再手写） |
| `mps-ffm::ABI_VERSION` | 2 → 3 |
| cosmos `ARENA_VERSION` / `BODY_SLOT_STRIDE` | 2/160 → 3/256 |

按旧层级号或旧槽偏移硬编码的宿主必须重编——这正是 `ABI_VERSION` 存在的理由。

### 2. 索引是 `num_bigint::BigInt`

```rust
pub struct DomainIndex { pub x: BigInt, pub y: BigInt, pub z: BigInt }
pub struct DomainLattice { edge_exp: u32 }        // 边长 = 2^edge_exp，默认 2^80 m
```

**类型无限，编码定长**——这两件事必须分开：

| | 是什么 | 上界 |
| --- | --- | --- |
| **类型** | `DomainIndex` 的三分量 | 无（`BigInt`） |
| **编码** | `to_bytes()` 的 96 字节 | `±2^255`（256 位补码） |

超宽的索引**拒绝**（`DomainIndexOutOfRange` / `COSMOS_FRAME_DOMAIN_OUT_OF_RANGE =
1011`），不截断。截断会把「第 `2^300` 号域」静默变成「第 `0` 号域」——两个相距
`1e100 m` 的空间叠在一起，而数值上没有任何异常。

256 位够不够「无限」：默认边长 `2^80 m ≈ 1.21e24 m`，编码覆盖 `2^255 × 2^80 = 2^335 m
≈ 7e100 m`，比可观测宇宙（`4.4e26 m`）大 **74 个数量级**。要越过它，先解决的会是
「f64 原点算不出来」（`2^335 m` 的 ulp 是 `1e85 m`），而不是索引宽度。

### 3. 这一级**故意**不追求逐位精确

星域（ADR-0055）能保证「原点精确、相邻换算逐位精确」，因为它把索引限制在 `2^52`。
宇宙域做不到：`index as f64` 在 `2^52` 之后就开始丢位。

这不是缺陷，是分层的**目的**——域只是粗锚点，域内的一切在下面的层级里用小量表达。
两条可执行后果（都有测试钉住）：

- `2^80` 处的 ulp 是 `2^27 m ≈ 1.3e8 m`，所以 `edge - 1.0 == edge`（「边界前 1 米」
  这一级不存在）；
- `local + origin` 的往返只有 f64 精度（≤ 数 ulp），**不能**像星域那样断言 `to_bits`
  相等。

### 4. 编码：每分量 32 字节大端补码

与星域同构（星域是 16 字节），理由相同：Java 的 `new BigInteger(byte[])` 吃的就是大端
二进制补码，两端不需要任何字节序/符号位约定。唯一要规范化的是写方向——
`BigInteger.toByteArray()` 返回最小长度（可能是 17 字节），Java 侧先补齐/截断到 32。

### 5. 加载 / 卸载 / 状态缓存

域是**帧级静态**数据（「域很少改变」是这个设计的前提），所以：

- **不进每体每步的热路径**。arena 槽里的域索引在**建帧时**编码一次（`DomainEntry`），
  热路径只 `memcpy` 96 字节，不做 `BigInt` 分配。
- **有生命周期**：`register → loaded ⇄ unloaded`。卸载时把**权威状态**（[ADR-0050]：
  每帧的 `origin/rotation/angular_velocity` + 每体的帧内坐标/速度）存进缓存，并
  **冻结**域内动态体（改 `Fixed`）。

**为什么卸载必须冻结**：只拷状态不冻结，体在卸载期间继续积分，缓存立刻过期；下次
加载会把它们拉回旧时刻——一次静默的「时间倒流」，比不缓存危险得多。

**卸载省的是什么**：已卸载域内的体在 arena 里表现为**空槽**（`gen = 0`），宿主因此
不再为它占镜像内存与带宽。**不省**进程内存——帧与体的槽位仍保留；真正的释放要靠
宿主丢弃整个世界。

### 6. 两个「格点帧」，别混

| 建法 | 层级 | 索引类型 | 编码宽度 | 精确性 |
| --- | --- | --- | --- | --- |
| `add_domain(..)` | `Domain` | `BigInt` | 96 字节 | 粗锚点（f64 精度） |
| `add_sector(..)` | `Sector` | `i128` | 48 字节 | 逐位精确（≤ `2^52`） |

分开两个字段（`Frame::domain` / `Frame::sector`）而不是合并成一个 `enum`：类型不同、
宽度不同、精确性不同，硬塞只会让每处使用都多一次分派，还把「谁更粗」这件事藏起来。

## 后果

- **宇宙可无限延展**：新域就是新根 + 新 BigInt 索引，不需要改任何既有域。
- **不活跃的域不占 arena 带宽**，且在重载时状态逐位回来（卸载前的帧内坐标/速度）。
- **破坏性**：层级号与 arena 槽布局都变了，`ABI_VERSION` 2→3、`ARENA_VERSION` 2→3。
- 已知限制：
  - 域注册表不释放内存（见 §5）；
  - 录制（v4）**尚未记录域元数据**：回放后域帧的 `sector()`/`domain()` 会消失
    （动力学仍逐位一致，因为原点被精确拷贝）。补它需要一个新录制版本，且域索引
    不能塞 f64 槽（256 位）——要用 8 × 32 位分肢或独立字节段。

## 相关代码

- `crates/mps-cosmos/src/domain.rs`（`DomainIndex` / `DomainLattice` / `DomainEntry` /
  `DOMAIN_INDEX_BYTES`）
- `crates/mps-cosmos/src/domain_registry.rs`（`DomainRegistry` / `DomainCache`）
- `crates/mps-cosmos/src/frames/hierarchy/domain.rs`（层级表项）
- `crates/mps-cosmos/src/frames/graph/create.rs`（`add_domain`）、`edit.rs`（`set_domain`）、
  `query.rs`（`domain_of`）
- `crates/mps-cosmos/src/arena.rs`（`ARENA_VERSION = 3`、`BODY_SLOT_STRIDE = 256`、
  `OFF_BODY_DOMAIN_INDEX`、`ChunkRef`）
- `crates/mps-cosmos/src/world.rs`（`enclosing_chunk`、`domain_register/unload/load`）
- `crates/mps-cosmos/src/ffi.rs`（`cosmos_frame_add_domain` / `domain_out` /
  `world_domain_of` / 6 个生命周期入口）
- `crates/mps-test/src/cosmos/domain.rs`（20 条）、`domain_registry.rs`（8 条）
- [ADR-0054](0054-cosmos-frame-hierarchy.md)（层级与 NCA）、
  [ADR-0055](0055-sector-lattice.md)（星域格点）、
  [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）、
  [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只收相对量）
