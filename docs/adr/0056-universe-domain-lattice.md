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

### 7. 文件存档（宇宙读存器）

进程内缓存不够用：宿主重启、崩溃、或者同时存在几千个域时，缓存得换出去。所以卸载
可以直接**落盘**——一个域名下的**整棵子树**存成**一个文件**（`crates/mps-cosmos/src/domain_store.rs`）。

# 存档是自包含的

「域里的一切」不只是坐标。归档带的是宿主眼里的整个世界切片：

| 内容 | 为什么必须存 |
| --- | --- |
| 帧拓扑（父帧） | 不存就只剩一堆孤立坐标，不知道谁挂在谁下面 |
| 层级（`FrameLevel`） | 「这是星系、那是恒星」是语义，从坐标推不出来 |
| **名字**（星系名/星域名/恒星名…） | 宿主靠它把帧号认成现实天体；帧图里没有别的来源 |
| 星域的格点元数据 | 重建时不能重新算（格参数可能已变） |
| 每帧 origin/rotation/omega + 每体帧内状态/所属帧/体型 | 权威状态（[ADR-0050]），逐位恢复 |

于是 `Frame` 多了一个 `name: Option<String>`（`FrameGraph::set_name`），恢复**不要求
帧已经存在**：一个只有同号域帧（外加体）的世界，能凭归档把星系→星域→恒星整棵子树
连名字一起重建出来。进程内的 `DomainCache` 仍是「帧必须已存在」的轻量路径，两者
职责不同，不要混。

名字有 **C ABI**（`cosmos_frame_set_name` / `cosmos_frame_name_len` /
`cosmos_frame_name_out`）与 **JNI**（`cosmosFrameSetName` / `cosmosFrameName`）。
这不是多余的一层：归档里存名字，而名字若只能从 Rust 设，宿主建出来的域归档里就永远
是 `None`——「存档包括星系名」会在实际用法里变成一次空头承诺。

三处刻意的选择：

- **两段式读取**（先 `name_len` 再 `name_out`）：ABI 不猜缓冲大小，也不会把半个
  UTF-8 码点写进调用方内存——`name_out` 在容量不足时**一个字节都不写**，只返回完整
  长度供扩容。
- **`null` 与空串同义**：都表示「清除」。存档里「没有名字」只有一个表示，否则往返
  之后「空名字」会冒充「无名字」。
- **非 UTF-8 拒绝**，不塞坏字符串。

Java 侧用原生 `String`（`jstring` ↔ UTF-8 的转换在 JNI 里做）；热路径不走这条路，
名字本来就不参与计算。

路径有两种用法，都存在：

| 用法 | 谁定文件名 | 适合 |
| --- | --- | --- |
| `save` / `load` | 库：`{edge_exp}_{x}_{y}_{z}.mpsdom` 由索引确定性推出 | 库自己管目录（测试、单机存档） |
| `save_archive_to` / `load_archive_from` | **调用方**：给一个绝对文件路径 | 宿主/FFI/JNI 需要自己决定存哪儿 |

**C ABI / JNI 一律走第二种，且路径必须是绝对的**（`cosmos_domain_archive` /
`cosmos_domain_restore` 的 `path` 参数）。传相对路径返回
`COSMOS_FRAME_ARCHIVE_PATH`(1013) 且**不改动任何状态**——先校验路径再卸载，避免
「写失败但域已经变成卸载态」这种半途状态。

为什么硬性要求绝对路径：相对路径的解析基准是**进程的工作目录**，而工作目录是宿主
随时会变的外部状态。同一个域两次卸载落到不同文件、或者写到宿主意想不到的目录，都是
这种「隐式基准」造成的。显式拒绝比替调用方猜安全。

目录不存在会自动创建；写入是原子的（同目录 `.tmp` + `rename`）。

格式是紧凑的自定义二进制（**v4**：帧段带拓扑/层级/名字/星域元数据 + i64 微秒时间戳，见 [ADR-0057]；不用 serde——
结构只有一份 schema，JSON/MessagePack 只会换来体积与依赖）。**省空间的四处全部无损**：

| 手段 | 省什么 |
| --- | --- |
| 字段省略位 | `origin == ZERO` / 恒等姿态 / `omega == ZERO` 各占 1 位，不写字节。恒等姿态一项就是 **32 字节** |
| LEB128 变长整数 | 计数、帧 id 增量、体句柄增量；帧 id 连续时每个 1 字节而不是 4 |
| 无对齐填充 | 没有 8 字节对齐空洞 |

**为什么不做有损压缩**：坐标是 f64，且必须**逐位恢复**（[ADR-0050] 的权威状态）。
量化会让「卸载再加载」不再是恒等变换，而那是存档唯一的正确性标准。剩下的字节几乎
全是 f64 本身（8 字节/个），这是无损的下界。测试用「把省略的默认值填成真值，体积
必须恰好增加 80+56 字节」把这条钉死。

三条健壮性：

- **原子写**：先写同目录 `.tmp` 再 `rename`，中途失败不会留下半个归档（半个归档比
  没有更糟——它看起来是合法的旧状态）；
- **校验和**（FNV-1a 64，覆盖头之后全部字节）：截断/位翻转直接报错，**不**解码出
  半个世界；尾部多余字节也报错；
- **三道恢复校验**：归档里的帧号必须与请求的帧一致、归档引用的每个帧必须仍在帧图里
  （归档只存状态不存拓扑）、校验和必须对。任何一条不过都**不**改动世界状态。

[ADR-0050]: 0050-frame-scoped-bodies.md

## 后果

- **宇宙可无限延展**：新域就是新根 + 新 BigInt 索引，不需要改任何既有域。
- **不活跃的域不占 arena 带宽**，且在重载时状态逐位回来（卸载前的帧内坐标/速度）。
- **破坏性**：层级号与 arena 槽布局都变了，`ABI_VERSION` 2→3、`ARENA_VERSION` 2→3。
- 名字是**语义层**：宿主终于能把帧号认成现实天体，且它随档往返。
- 已知限制：
  - 域注册表不释放内存（见 §5）；
  - **存档只存体的状态，不存体的定义**（几何/质量/碰撞体）。恢复要求这些句柄已经
    存在，所以「进程重启后冷启动」现在做不到——那需要世界级快照（另一层）；
  - ~~录制（v4）尚未记录域元数据~~ **已落地（v5）**：新增独立的域段，每项 27 个
    f64 槽（帧 id / `edge_exp` / 有无索引 / 24 个 32 位半肢）。域索引**不能**用
    `f64::from_bits` 打包：负索引补码以 `0xFF` 开头，位模式正是 **NaN**，Java 的
    `double` 往返会把它 quiet 掉。C ABI 是 `cosmos_world_export_frame_domains` /
    `debug_recording_push_frame_domain`，JNI 同名 camelCase。见
    [ADR-0058](0058-world-snapshot.md)（世界快照同时补上了「体定义」那一层）。

## 相关代码

- `crates/mps-cosmos/src/domain.rs`（`DomainIndex` / `DomainLattice` / `DomainEntry` /
  `DOMAIN_INDEX_BYTES`）
- `crates/mps-cosmos/src/domain_registry.rs`（`DomainRegistry` / `DomainCache`）
- `crates/mps-cosmos/src/domain_store.rs`（`DomainStore` / `save_to` / `load_from` / 归档编解码）
- `crates/mps-cosmos/src/frames/hierarchy/domain.rs`（层级表项）
- `crates/mps-cosmos/src/frames/graph/create.rs`（`add_domain`）、`edit.rs`（`set_domain`）、
  `query.rs`（`domain_of`）
- `crates/mps-cosmos/src/arena.rs`（`ARENA_VERSION = 3`、`BODY_SLOT_STRIDE = 256`、
  `OFF_BODY_DOMAIN_INDEX`、`ChunkRef`）
- `crates/mps-cosmos/src/world.rs`（`enclosing_chunk`、`domain_register/unload/load`）
- `crates/mps-cosmos/src/ffi.rs`（`cosmos_frame_add_domain` / `domain_out` /
  `world_domain_of` / 6 个生命周期入口）
- `crates/mps-test/src/cosmos/domain.rs`（20 条）、`domain_registry.rs`（8 条）、
  `domain_store.rs`（16 条，含空世界重建）、`world_store.rs`（11 条，含冷启动与卸载态）、`ffi.rs`（+3 条帧名 ABI）
- [ADR-0054](0054-cosmos-frame-hierarchy.md)（层级与 NCA）、
  [ADR-0055](0055-sector-lattice.md)（星域格点）、
  [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）、
  [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只收相对量）
