# 0063 — 世界快照 v5 与天体目录 ABI

- 状态：接受
- 日期：2026.8.26（从 [ADR-0059](0059-solar-system-ephemeris.md) 拆出）
- 相关：[0058](0058-world-snapshot.md)（世界快照 v1–v4）、[0061](0061-galactic-and-stellar-gravity.md)、[0062](0062-exoplanets-and-precision.md)、[0060](0060-recenter-in-framed-worlds.md)

## 本篇范围

让**恒星与系外行星引力源能存能读**（`WORLD_ARCHIVE_VERSION` 4 → 5），以及把它们
暴露给 C ABI / JNI 的七个入口。附带记下 `CelestialSource::position` 口径的明确化。

这是「把银河系存档」从**不可用**变成可用的那一步：在此之前，带恒星引力源的世界根本
存不下来。
## 世界快照 v5：让恒星与系外行星**能存能读**

### 修之前的洞

`WorldArchive` 的天体源用 `u8 body_id` 表达身份，而 `CelestialBodyId` 是只有 10 个
太阳系天体的封闭枚举。比邻星、TRAPPIST-1 e 这些源在归档里写成
`CELESTIAL_ID_UNKNOWN(255)`，还原时 `celestial_body_id_from_u32(255)` 拿到 `None`，
于是：

```text
RESTORE FAILED: UnknownCelestial(255)
```

**也就是说，带恒星引力源的世界根本存不下来。**「把银河系存档」在做出恒星源的那两轮
之后一直是**不可用**的，直到这次才真正打通。

### v5 的编码

判据**只有一个** `body_id`，所以编解码严格对称：

```text
u8 body_id
  == 255 → u8 kind, str name      (非太阳系天体)
  != 255 → 无附加字段              (太阳系天体，与 v4 逐字节相同)
3×f64 position, varint frame, varint max_degree, ...
```

`kind`：`0` = 恒星（`mps_formula::stellar_bodies`），`1` = 系外行星
（`crate::exoplanets`）。`0xFF` 是**非法类别**，用于「有 id 哨兵但没有名字」的无名
天体——解码端于是明确报 `celestial_body_kind` 损坏，而不是把后续字节当名字读成垃圾。

`WORLD_ARCHIVE_VERSION` 4 → 5。读取区间是 `MIN..=VERSION`，所以 v1–v4 档照旧可读
（`v1_archives_stay_readable` 仍绿）。

### 为什么存**名字**而不是表下标

`NEARBY_STARS` 与 `EXOPLANETS` 都会因为补数据而重排。下标会**静默**指到另一个天体上
——一份存档在升级后动力学悄悄变了，而且没有任何报错。名字不会。代价是每个非太阳系
源多几十字节，而天体源通常只有个位数到几十个。

### 名字找不到时报错，不猜

`WorldStoreError::UnknownCelestialName(String)`（新增）。变异验证：把查找改成
「找不到就取第 0 个」，`unknown_stellar_name_is_rejected_not_silently_substituted`
立刻给出 `expected UnknownCelestialName, got Ok(())`。

静默替换比读档失败糟糕得多——这与本 ADR 反复出现的主题是同一条：**宁可拒绝也不猜**。

### `WorldStoreError` 失去 `Copy`

`UnknownCelestialName(String)` 带 `String`，所以整个枚举从 `Copy` 降为 `Clone`。
所有 `match`（FFI 错误映射、还原路径）都改成按引用匹配——编译器逐个指出，没有遗漏。

### 验收

- 30 个恒星源 + 11 个系外行星源 → 存盘 → 读盘 → **全部还原**，`GM` 逐位相同、`frame`
  与 `position` 相同、顺序保持；
- 伪造名字 → `UnknownCelestialName("Nibiru")`；
- 无名天体 → 解码期 `InvalidData`（不是还原期）。
## 收口：`position` 口径明确化 + C ABI / JNI 出口

### 修掉 `recenter` 破坏带帧引力源

`recenter` 原来无差别地给**所有**天体源 `position += offset`。对带帧源这是错的：
它的 `position` 是**帧内**坐标，帧原点由帧图定义、不随 `recenter` 移动。

实测后果：30 个恒星源的 `position` 从 `ZERO` 变成 `-1e9`，恒星被挪离自己的帧原点，
**引力直接算错且不报错**。

修法与刚体一致：`recenter` 只挪**根帧视图**，帧内状态逐位不变。所以只平移
`frame == None` 的源。守门测试
`recenter_leaves_framed_sources_alone_but_moves_root_sources` 变异回旧行为时给出
`DVec3(0,0,0) became DVec3(-1000000000, 0, 0)`。

### `position` 的口径写进字段文档

原文档只写「世界坐标」，与 `localize_celestials_for` 的同帧分支矛盾。现在是一张表：

| `frame` | `position` 的含义 | 谁平移它 |
| --- | --- | --- |
| `None` | 根帧（世界）坐标 | `recenter` 会平移 |
| `Some(f)` | `f` 的**帧内**坐标 | `recenter` **不**动它 |

并新增唯一正确的换算入口 `CosmosWorld::celestial_root_position`（C ABI：
`cosmos_world_celestial_root_position`）。想拿「这颗恒星在根帧里到底在哪」必须走它，
不能直接读 `position`。

### 七个新 C ABI 入口

| 入口 | 作用 |
| --- | --- |
| `cosmos_world_build_nearby_stars(world, galaxy)` | 建邻近恒星的 `Star` 帧 |
| `cosmos_world_register_stellar_gravity(world, n)` | 注册恒星引力源（`n=0` 全量） |
| `cosmos_world_build_exoplanets(world)` | 建系外行星的 `Planet` 帧 |
| `cosmos_world_register_exoplanet_gravity(world)` | 注册行星引力源 |
| `cosmos_world_celestial_root_position(world, index, out)` | 源的根帧位置 |
| `cosmos_world_celestial_count(world)` | 源数量 |
| `cosmos_frame_by_name(world, name, name_len)` | 按名字查帧 |

`cosmos_frame_by_name` 是这一组的关键：有了它，`build_*` 入口**不必**输出句柄数组，
宿主也不必自己遍历帧树。名字本来就是宿主与数据层之间的天然键（恒星名、行星名）。

### 踩到的坑：FFI 帧句柄是 **1-based**

`galaxy` 参数第一次写成 `FrameId::from_index(galaxy)`，漏了 `- 1`。后果是查到一个
错位的帧，`add_sector` 报 `LevelOutOfOrder`（错误码 `1014`），JNI fixture 直接红
（`30 catalogued nearby stars, got 1014`）。

`cosmos_frame_set_name` 用的是 `frame.saturating_sub(1)`，`cosmos_frame_by_name` 返回
`index + 1`——**FFI 面的帧句柄一律 1-based，`0` 表示没有**。这条现在有专门断言。

### JNI 与 fixture

新增 7 个 JNI 方法（`JNI_METHOD_COUNT` 736 → 743），并把它们**接进 Java fixture 的
实际调用**——Rust 侧全绿不代表 CI 会绿。

fixture 里同时修了一处**因新增帧而失效的假设**：原来扫录制 scope 槽时假设「第一个带
区块标记的 scope 就是本 fixture 建的那个 (3,-2,7)」。预置目录额外建了 30 个星域帧，
每个都带标记，于是断言扫到了别的星域。改成按**具体区块值**匹配。

这也是「加数据会让别处的假设失效」的一个实例：新功能不该只测新代码，还要跑一遍旧
断言，看它们依赖的前置条件是否还成立。

### 一个新增的通用查询

`FrameGraph::frame_by_name` / `frames_named`。线性扫描，不维护反向索引——帧数量是
场景级的（几十到几百），而维护索引会在 `set_name` 时引入「索引与真值不一致」这一整类
bug。真需要频繁按名字查时再优化。
