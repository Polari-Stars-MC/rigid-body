# 0054 — cosmos 的标准参考系层级：星系 → 星域 → 标定点 → 恒星 → 行星 → 卫星

> **2026-11-29 变更（[ADR-0056](0056-universe-domain-lattice.md)）：链上多了一级。**
> 「宇宙」理论无限、建不成帧，所以在它下面插入 **宇宙域（`Domain`，序号 1）**，
> 索引是 `num_bigint::BigInt`。现在的链是 **8 级**：
>
> ```text
> 宇宙(0) → 宇宙域(1) → 星系(2) → 星域(3) → 多星标定点(4) → 恒星(5) → 行星(6) → 卫星(7)
> ```
>
> 于是本条的旧编号全部 **+1**（星系 1→2、星域 2→3、标定点 3→4、恒星 4→5、
> 行星 5→6、卫星 6→7），深度预算 6→7。这是**破坏性**改动，`mps-ffm::ABI_VERSION`
> 同步 2→3。下文提到的序号是写这一条时的样子。

> **2026-11-29 补记：`crates/mps-cosmos/src/frames.rs` 已拆成 `frames/` 目录。**
> 本条定下的七级层级原先挤在一个 900 行文件里，读起来找不到「卫星是怎么定义的」。
> 现在按「一个概念一个文件」拆开，**行为与 ABI 一位未变**（1742 条测试在拆分前后
> 全绿）：
>
> ```text
> frames/level.rs            FrameLevel 枚举 + MAX_FRAME_DEPTH（= LEVELS.len() - 1）
> frames/hierarchy/          每级一个文件，各自声明名/尺度/是否格点区块
>   mod.rs  universe.rs  galaxy.rs  sector.rs
>   barycenter.rs  star.rs  planet.rs  satellite.rs
> frames/id.rs  frame.rs  error.rs
> frames/graph/              mod.rs（本体+槽分配）/ create / edit / query / transform
> ```
>
> `MAX_FRAME_DEPTH` 不再是手写的 `6`，而是由 `hierarchy::LEVELS` 的长度算出——
> 手写的数字迟早和层级表脱节，而「深度够不够放下标准链」正是那张表存在的理由。
> 文末「相关代码」里的 `frames.rs` 路径是当时的样子，现行布局见上表。

## 背景

[ADR-0049](0049-reference-frame-graph.md) 给了帧图，[ADR-0050](0050-frame-scoped-bodies.md)
给了帧作用域，[ADR-0051](0051-rotating-frame-dynamics.md) 给了转动帧。三块合起来
能跑多尺度动力学，但它们**没有回答一个更基本的问题**：cosmos 的坐标系到底长什么
样？没有这个约定，每个宿主会自己发明一套，然后互相不可组合。

本条就是那个约定，并且把它做成**可校验的**，而不是写在文档里的建议。

## 决定

### 1. 层级只有一条链，子帧必须严格更深

```text
宇宙(0) → 星系(1) → 星域(2) → 多星标定点(3) → 恒星(4) → 行星(5) → 卫星(6)
```

`FrameLevel` 是 `#[repr(u8)]` 的枚举，序号即尺度序。校验规则只有一条：

```
child.rank > parent.rank      // 严格更深
```

`add_child_leveled` 在父帧**已声明层级**时执行它，违反返回
`FrameError::LevelOutOfOrder` / `COSMOS_FRAME_LEVEL_OUT_OF_ORDER`（`1009`）。

三条刻意保留的宽松：

- **允许跳级**（行星直接挂在星系下）：现实里确实存在无恒星的行星，强行要求中间
  层级只会逼宿主造填充帧。
- **未声明层级的老帧不校验**：没有信息可校验，拒它等于破坏兼容。`add_child`
  保持「通用入口」语义，层级校验只属于 `add_child_leveled`。
- **同级也不允许**（卫星下再挂卫星）：那不是一个尺度层级，而应该是一个帧内的
  坐标偏移。若确实需要，用姿态/原点表达。

**为什么不只靠深度上限**：深度只是一个数，它挡不住「卫星挂在宇宙根下」。那种图
数值上完全能换算，但它**丢掉了几何意义**——跨尺度换算会绕开应有的公共祖先，
回到「两个 `1e26` 相减」。层级让这类错误在建图时失败，而不是等某条轨迹悄悄偏了
几个量级才发现。

### 2. 深度预算 6 = 完整链的长度，不留冗余

`MAX_FRAME_DEPTH` 从 `3` 提到 `6`，正好覆盖「宇宙→…→卫星」。再深的链该用**解析
传播**，而不是继续叠坐标系。

**深度不直接吃精度，但根帧视图会。** 这是本条最容易搞混的一点：

| 用途 | 走哪条口径 | 6 级之后 |
| --- | --- | --- |
| 力评估 | 最近公共祖先（NCA） | 每步减法都在**本级尺度**上，误差可忽略 |
| 缓存视图（`translation` / `origin_in_root`） | 沿链累加到根 | 每次加法在当量级舍入，`1e26` 处误差可达几倍 ulp（~`1e11 m`） |

所以规则是硬的：**根帧视图只给宿主看，绝不进力评估**。这也是
[ADR-0050](0050-frame-scoped-bodies.md) 把帧内坐标定为权威值的同一条理由。

### 3. 多恒星：一个相对点，谁绕谁不必回答

双星/聚星系统里「恒星 A 绕恒星 B」是个假问题——两者都绕**公共质心**。
`FrameLevel::Barycenter` 就是那个标定点的层级：

```
星域 → 标定点(origin = Σmᵢrᵢ / Σmᵢ) → 恒星A
                                    → 恒星B
```

`FrameGraph::set_barycenter(id, &[(pos, mass)])` 按质量加权算原点，
`cosmos_frame_set_barycenter` 是它的 ABI 形态（`[x,y,z,mass]` 扁平数组）。

**坐标必须在标定点这一级表达**，不是根帧：`1e26` 处算质心会把 `1e16` 的星间距
整个抹掉（[ADR-0049](0049-reference-frame-graph.md) 同一条算术）。质量加权用的是
逐项乘加的固定顺序，所以同一组输入永远给出同一个原点（确定性）。

副产品：两颗星是**同级帧**，`can_interact` 判据、Hill 球计算、潮汐项都自然成立，
不需要为「谁是主星」写特例。

### 4. 力评估改走 NCA，天体源自己带帧

这是本条的**核心工程改动**，也是让 5 级链在数值上真正成立的前提。

原来的做法：天体源存根帧坐标，探针在帧 F 里，用
`source_root − origin_root(F)` 定位。对**一级**链这是对的（ADR-0050 §2）。但五级
链上 `origin_root` 是沿链累加出来的，它自己就带着 `1e11 m` 量级的舍入——星与行星
`1.5e11 m` 的间距在那个量级上只剩一位有效数字，**引力方向会算歪**。

所以：

```rust
pub struct CelestialSource {
    pub position: Vector,              // 本帧里的坐标
    pub frame: Option<FrameId>,        // 本帧句柄（None = 根帧）
}
```

世界侧按探针帧用 `FrameGraph::position_in`（NCA 口径）把源降到探针坐标系，
结果放进 `AccelContext::celestial_positions`；力律仍然只吃 `Offset`——
[ADR-0048](0048-relative-quantities-in-force-laws.md) 的分层一点没变，定位是**调用
方**的职责。

守门 test `nca_beats_root_by_orders_of_magnitude_on_a_five_level_chain` 同时给出
**反证与正证**：同一个 `1.5e11 m` 的星-卫星间距，绕根误差 `>1e8 m`，NCA 误差
`<1km`，差距 ≥5 个量级。这条测试就是「为什么必须 NCA」的可执行证据。

### 4b. n-body 源同样必须带帧（同一理由，后补）

`NBodySource` 的位置原先取自 `body.translation()`——根帧缓存视图。同一个算术问题
在一级链上不出现（[ADR-0050](0050-frame-scoped-bodies.md) §2），五级链上必错。

`CosmosWorld::prepare_frame_view(probe_frame)` 每个带帧探针刷新四张**已定位**表：

| 表 | 内容 |
| --- | --- |
| `scratch_celestial_local` | 天体源坐标（与 `celestials` 同序） |
| `scratch_source_positions_local` | n-body 源位置（与 arena slot 同索引） |
| `scratch_source_pos_gm_local` | 同样的位置 + `gm`（SOA 紧凑表，全 monopole 热路径） |
| `scratch_sun_local` | 太阳位置（光压扰动） |

源**自己声明的帧**决定口径：

| 源的情形 | 口径 |
| --- | --- |
| 源刚体带帧 | `position_in`（NCA，精确） |
| 源刚体不带帧 | `position_from_root`（只能走根——它没有别的坐标可言） |

第二行是**已知次优路径**，但不是回归：不带帧的源本来就只有根帧坐标。规则因此很
直白：**要跨尺度 n-body，源就必须带帧**。

一个由这次改动带来的结构性简化：源都预先定位好了，`AccelContext::frame_origin`
对带帧探针可以是 **`Offset::ZERO`**。这消掉了一类隐蔽 bug——「表已定位 + 又减
一次帧原点」等于双重定位，在 `1e26` 上直接错两个量级。

守门 test `nbody_gravity_crosses_frames_via_nca` 里，探针在行星帧、n-body 源住在
恒星帧：加速度量级与 `GM/r²`（≈8.14 m/s²）吻合到 5% 以内、方向朝源。反证部分是
**位移整个塌成 0**（`7e6 m` 远小于 `1e26` 的一个 ulp）——不是「差一点」，是根本没
被表示出来，这才是源必须带帧的真正理由。

### 5. 彗星捕获 = 跨帧重挂，不是搬坐标

彗星走周期轨道，进入行星希尔球后被**捕获**——它从此属于行星系，权威坐标从
「相对恒星的坐标」变成「相对行星的坐标」。逃逸是反向。

`FrameScope::reparent(handle, new_frame)` / `cosmos_body_reparent_frame`：

```text
位置：position_in(new_frame, old_local, old_frame)        ← NCA，路径最短
速度：v_new = v_old + ω_old×r_old − ω_new×r_new           ← 各自帧的牵连速度
```

**为什么位置必须走 NCA**：旧坐标在恒星系是小量、新坐标在行星系也是小量，但中间
那段 `1.5e11 m` 的差只能在**行星-恒星的公共祖先**里算。绕根会让两边都变成 `1e26`
量级，`1.6e10 m` 的 ulp 直接把捕获后的轨道打成噪声。

**为什么速度要换基**：转动帧的牵连速度 `ω×r` 两边不同。不换基的话捕获瞬间速度
会有 `ω×r` 量级的跳变——那是最难查的一类 bug，因为位置看着对。

捕获成功后立刻重建 `translation` 缓存视图（宿主/arena 读的是它）。失败时返回
`Err` 且**不改任何状态**：捕获失败比捕获到错的位置好。

### 6. 「被捕获」是操作，不是属性

没有「捕获状态」字段。一颗彗星是否被捕获，等价于**它的权威状态在哪个帧里**。
好处是单一事实来源：问「这是行星际还是行星系天体」就是问 `FrameScope::state`
的 `frame` 字段，不会出现「标记说被捕获但坐标还在日心系」的不一致。

## 后果

- **五级链端到端可用**：`five_level_chain_supports_live_dynamics` 在
  `1e26 m` 外的行星帧里住一个体，60 步走出 452 km，全程帧内小量。
- **深度 3 → 6** 是**行为变更**：原来建第 4 层会返回 `DepthExceeded`，现在允许到
  第 6 层。ADR-0049 的守门测试（`depth_limit_is_enforced`）与 C ABI 测试都跟着
  改了断言——行为变了就改测试，而不是留个绿的错误期望。
- **默认路径仍逐位不变**：`CelestialSource::frame = None` 与「不带帧的体」走原来的
  根帧口径，`celestial_positions: None` 时 `celestial_segment` 的分支与改动前完全
  一致。
- 新增 C ABI 6 个入口：
  | 入口 | 作用 |
  | --- | --- |
  | `cosmos_frame_add_child_leveled` | 按层级建帧并校验单调 |
  | `cosmos_frame_set_barycenter` | 多恒星标定点（质量加权质心） |
  | `cosmos_body_reparent_frame` | 彗星捕获/逃逸 |
  | `cosmos_frame_level` | 读帧声明的层级 |
  | `COSMOS_LEVEL_*` 常量 7 个 | 层级序号（0..=6） |
  加状态码 `COSMOS_FRAME_LEVEL_OUT_OF_ORDER = 1009`。
- 已知未覆盖：
  - ~~**n-body 源的位置仍按根帧**~~ —— **已实现**（见 §4b）。剩下的边界是「源必须
      自己声明帧」：不带帧的源只能走根帧口径，这是它的坐标本身决定的，不是遗漏；
  - **捕获判据不在本 crate**：希尔球入/出事件由宿主判断，cosmos 只提供「重挂」这个
      原子操作。把判据内置会让「何时捕获」变成一个库策略，而它是仿真设计的选择；
  - **重挂不写录制事件**：v3 事件段目前只有碰撞三类。要让「捕获」进入回放，需要在
     事件段加一种 `frame-change`，并让回放器消费它；
  - **嵌套转动仍拒绝**（[ADR-0051](0051-rotating-frame-dynamics.md)）：标定点帧本身
      转动（聚星系统的整体自转）目前会让住进去的体被拒。

## 相关代码

- `crates/mps-cosmos/src/frames.rs`（`FrameLevel`、`MAX_FRAME_DEPTH = 6`、
  `add_root_leveled`、`add_child_leveled`、`set_barycenter`、
  `FrameError::LevelOutOfOrder`）
- `crates/mps-cosmos/src/frame_scope.rs`（`reparent`）
- `crates/mps-cosmos/src/gravity.rs`（`CelestialSource::frame`、
  `offset_to_prelocalized`）
- `crates/mps-cosmos/src/integrator.rs`（`AccelContext::celestial_positions`）
- `crates/mps-cosmos/src/world.rs`（`prepare_frame_view`、`localize_celestials_for`、
  `reparent_frame`）
- `crates/mps-cosmos/src/ffi.rs`（6 个新入口 + `COSMOS_LEVEL_*`）
- `crates/mps-test/src/cosmos/frames.rs`（层级/标定点/NCA/捕获/跨帧 n-body，10 条）
- [ADR-0048](0048-relative-quantities-in-force-laws.md)（力律只接收位移）、
  [ADR-0049](0049-reference-frame-graph.md)（帧图与 NCA）、
  [ADR-0050](0050-frame-scoped-bodies.md)（帧内坐标是权威值）、
  [ADR-0051](0051-rotating-frame-dynamics.md)（转动帧）