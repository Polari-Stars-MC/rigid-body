# 0058 — 世界级快照：让「存盘 → 重启 → 继续跑」成立

## 背景

[ADR-0056](0056-universe-domain-lattice.md) §7 的 `domain_store` 能把**一个域**卸载到
文件再读回来。但它只存**状态**（帧内坐标、速度、体型），不存**体的定义**（质量、惯量、
阻尼、`gravity_scale`）。于是那份档有个隐形前提：

> 宿主必须先用**同样的参数**把体重建一遍，档里的状态才有地方落。

换句话说它只能**同进程**读回。「进程退出之后还能接着跑」——存盘最基本的那个用途——
做不到。本 ADR 补上这一层。

## 决定

### 1. 快照存「整个世界」，而不只是状态

| 内容 | 为什么必须存 |
| --- | --- |
| 世界配置：`dt` / 积分器 / Verlet 子步 / 软化 / 重力锚 / 求解迭代 / CCD | 不存就用默认值跑，轨迹从第一步就分叉 |
| 时间戳（`i64` 微秒） | 续跑要接在同一条时间轴上（[ADR-0057](0057-universe-timestamp.md)） |
| 帧图：拓扑 / 层级 / 名字 / 原点 / 姿态 / 角速度 / 星域 / 宇宙域 | 见 ADR-0054/0055/0056 |
| **体的定义**：质量、主惯量、体型、线性/角阻尼、`gravity_scale`、局部质心 | 这些是**输入**，坐标推不出来 |
| 体的状态：所属帧、帧内位置、速度、角速度 | 权威状态（[ADR-0050](0050-frame-scoped-bodies.md)） |
| **n-body 引力源**：句柄、`gm`、离散质点、边界半径、近场倍率 | 少了质点，不规则源退化成单质点——引力变了但不报错 |
| **天体源**：id、位置、所在帧、展开阶数、`enabled`、J 带谐系数 | 少了 J 带谐，行星扁率项消失——同样不报错 |

### 2. 刻意**不**存的两样

- **碰撞体**：`mps-cosmos` 从不创建 collider（`satellite_builder` 只设惯量），没有
  可存的几何。真要存碰撞体是 `mps-core` 世界的事。
- **半径**：刚体上只留**派生**的惯量，半径读不回来。硬存半径就得反解
  `I = 2/5·m·r²`——在 `r` 很小时那个除法数值不稳，而惯量本身是精确可读的、也正是
  积分真正用到的量。所以存 `mass + principal_inertia`，重建时直接喂
  `MassProperties::new(local_com, mass, inertia)`。

### 3. 积分器用**显式序号**，不用 `as u8`

```rust
pub fn integrator_code(i: OrbitIntegration) -> u8     // 0 = RapierForce … 5 = ForestRuth8Kahan
pub fn integrator_from_code(code: u8) -> Option<OrbitIntegration>
```

`enum` 的默认判别值是**声明顺序**：在中间插一个新积分器，所有旧档案就会读成错误的
积分器。轨迹会以错误的阶数前进，每一步都偏，而且没有任何数值会报错。显式映射把
「档案里的 2 指哪个积分器」变成一份可审的契约；未知序号返回 `None` 而不是猜默认值。

### 4. 冷启动的语义是「变成那个世界」，不是「合并」

`restore_world` 会**先清空**现有帧图 / 体 / 引力源。合并听起来更灵活，实际只在句柄
不冲突时才对；一旦冲突就产生一个谁都解释不清的混合体，而且失败是静默的。

### 5. 对不上就拒绝，不猜

`WorldStoreError` 的每个变体都是「宁可拒绝也不猜」的分支：

| 变体 | 触发 | 猜错的后果 |
| --- | --- | --- |
| `UnknownIntegrator(u8)` | 档案比本程序新 | 用别的阶数积分，每步都偏 |
| `FrameIdMismatch` | 重建出的帧号与档案不符 | 拓扑错位，体挂到错的帧 |
| `HandleMismatch` | 重建出的体句柄与档案不符 | 状态落到别的体上 |
| `UnsupportedBodyType` | 出现 `SoftFrame` | 宇宙世界不产生它，近似必错 |
| `UnknownCelestial(u8)` | 天体 id 不认识 | 用错的天体数据算引力 |
| `Frame(_)` | 帧图拒绝重建 | — |

C ABI 上统一映射成 `COSMOS_FRAME_WORLD_INCOMPATIBLE`(1014)——它与 `1012`（磁盘坏）
分开：这不是「文件坏了」，而是「档案与本程序的世界模型不同源」，宿主该提示用户升级
而不是重试。

### 6. 格式与**迁移策略**（当前 v2）

与 `domain_store` 同一套原语（LEB128 varint、zigzag、FNV-1a 校验和、`.tmp` + `rename`
原子写），所以两边的健壮性行为一致：魔数/版本/校验和/截断/尾部多余字节全部报错。

```text
u32 magic "MPSW" | u16 version | u8 reserved | u64 checksum
varint timestamp_micros（zigzag）
配置：f64 dt | 3×f64 gravity | varint 迭代 | varint ccd | f64 软化 | u8 积分器 | varint 子步
varint frame_count | 每帧：id 增量 / 父帧 / 层级 / 标志位 / [状态] / [星域] / [域] / [名字]
varint body_count  | 每体：句柄 / 体型 / 标志位 / 质量 / 惯量 / 阻尼 / 质心 / 帧 / 状态
varint nbody_count | 每源：句柄 / gm / 质点表 / 边界半径 / 近场倍率
varint celestial_count | 每源：id / 位置 / 帧 / 阶数 / enabled / J 带谐
varint domain_slot_count | 每项：帧号 / 加载位          ← v2
u8 arena_flag [| varint max_bodies | varint max_commands]  ← v2
```

**版本判断是区间而不是等值**：`decode_world` 接受
`WORLD_ARCHIVE_MIN_VERSION..=WORLD_ARCHIVE_VERSION`。

| 方向 | 结论 | 理由 |
| --- | --- | --- |
| 新程序读旧档 | **必须成功** | 新字段一律可缺省（v1 没有 arena 段 → `arena == None`） |
| 旧程序读新档 | **必须拒绝** | 缺字段补不出来，猜一个默认值是静默错误 |

等值判断会让「每加一个字段 = 旧档全废」，这不该是加字段的代价。守门测试
`v1_archives_stay_readable` 手工拼一个 v1 档（去掉 arena 段、重算校验和），断言它能
解码且 `arena == None`；同时断言版本号改成未来值的档被拒绝。

新增段一律追加在末尾、并用**版本号**（而不是「还有没有字节」）决定读不读——靠长度
猜会在 v3 再加一段时猜错。

## 后果

- **「存盘 → 重启 → 继续跑」成立**：冷启动后的世界与「一直没停」的世界在同一时刻
  逐位一致（有守门测试）。
- 会话级 `domain_archive` 仍然是轻量路径：只想换出一个域时不必存整个世界。
- 新增 C ABI 2 个入口：`cosmos_world_save` / `cosmos_world_load`（绝对路径，
  与 `cosmos_domain_archive` 同一套路径约束）。
- 新增错误码 `COSMOS_FRAME_WORLD_INCOMPATIBLE = 1014`。
- 快照格式从 v1 升到 **v2**（新增域注册表段与 arena 段），但 v1 档仍可读——见 §6。
- 已知限制：
  - 不含碰撞体与半径（见 §2）。

### 8. arena 只存**容量**，不存内容

共享 arena 是**宿主映射的输出通道**，不是世界状态。所以快照只记
`(max_bodies, max_commands)`，冷启动后按同样规格重建一块**空** arena。

把旧内容拷过去是错的：宿主会看到属于上个进程（甚至上个时间点）的陈旧读数，而
arena 的语义是「这一帧的状态」。容量才是「宿主需要多大缓冲」这个问题的答案。

重建时机放在恢复流程**最后**：`create_shared_arena` 会清 `arena_idx_map`，而恢复体
时可能已经填过它——先建 arena 再恢复体会让映射在 flush 之前就失效。

### 7. 域注册表也要存（一处会**静默冻结**的陷阱）

domain_unload 会把域内的动态体改成 Fixed 冻结。所以「直接读活体的 body_type」
存出来的快照，存的是**冻结态**而不是定义。冷启动后注册表又是空的，没有任何人解冻——
结果是那些体**永久静止，且不报错**。

所以快照里多两样：

1. **注册表条目 + 各自加载态**（ArchivedDomainSlot { frame, loaded }）；
2. **体定义取卸载缓存里的原值**：DomainCache 存的正是卸载**前**的体型与权威状态。

恢复时先全部登记、再把 loaded == false 的域重新 domain_unload 一次，让「卸载态」
这个状态本身也活过来。守门测试 unloaded_domains_survive_the_roundtrip 钉住三步：
存的体型不是 Fixed、恢复后注册表说「卸载」、domain_load 之后体变回动态。

## 相关代码

- `crates/mps-cosmos/src/world_store.rs`（`WorldArchive` / `ArchivedBody` /
  `ArchivedNBody` / `WorldStore` / `WorldStoreError` / 编解码）
- `crates/mps-cosmos/src/world.rs`（`build_world_archive` / `restore_world`）
- `crates/mps-cosmos/src/ffi.rs`（`cosmos_world_save` / `cosmos_world_load`）
- `crates/mps-test/src/cosmos/world_store.rs`（9 条：冷启动逐位一致、体定义、
  引力源、配置、确定性、损坏检测、路径、帧身份、ID 不符拒绝）
- [ADR-0056](0056-universe-domain-lattice.md)（域存档）、
  [ADR-0057](0057-universe-timestamp.md)（时间戳）