# 0046 — 无损精度：按「误差发生在哪个阶段」选方法，而不是选一个万能类型

## 背景

ADR-0042~0045 把精确算术限制在判定路径，理由是累积路径位宽爆炸。
但它们回答的是「用什么类型」，没回答用户真正的问题：
**现阶段 f64 的精度丢失到底丢在哪，能不能无损？**

答案取决于**误差发生在哪个阶段**，三个阶段的药完全不同，混用会得出错误结论：

| 阶段 | 例子 | 补偿运算能救吗 |
| --- | --- | --- |
| 计算：多次累加 | 力 / 冲量 / 能量求和 | ✅ 能 |
| 计算：乘加链 | 点积、惯性张量、能量 | ✅ 能 |
| **存储：大坐标小数** | 1e12 处的 1 微米 | ❌ **不能** |
| 判定：符号 / 包含 | 点在线哪侧 | ❌ 浮点都不行（ADR-0044） |

最关键的一条负结果：**把运算升级成 double-double 救不了在存储阶段就丢掉的位。**
实测 1e12 量级下分辨 1 微米：

| 存法 | 结果 | 相对误差 |
| --- | ---: | ---: |
| f64 存坐标，f64 相减 | 0 | **1.0（全错）** |
| f64 存坐标，DD 相减 | 0 | **1.0（DD 也救不了）** |
| DD 存坐标，DD 相减 | 1e-6 | **0** |
| 相对近邻原点存，f64 相减 | 1e-6 | **0** |

数据与复现见 [evidence/lossless-precision-methods.md](../evidence/lossless-precision-methods.md)。

## 决定

### 1. 累加路径：继续用补偿求和，不引入新东西

`KahanSum` / `KahanVec3`（`crates/mps-formula/src/math.rs`）已经覆盖主要受力路径
（`forces.rs`、`aerodynamics.rs`、`interaction.rs`）。实测在「1e8 基底上叠 1e-3 增量」
的场景里，naive 相对误差 8.46e-12，Kahan **0**。成本 1.5×。

**决定：保持现状，把缺口补上而不是换方法。** Neumaier 只在「求和项量级跨度大且
和可能变小」时优于 Kahan，成本 2.8×；本仓库的力累加不属于这一类，不换。

### 2. 存储路径：`mps-core` 补浮动原点（本轮最高价值的动作）

**这是当前最大的精度缺口，而且是零成本能修的。**

`mps-cosmos` 有 `cosmos_world_auto_recenter`（枢轴超阈值即以它为参考重定位），
`mps-core` 的通用世界**没有**。而通用世界正是 Minecraft 宿主用的那个——
方块坐标上到 3e7、加上实体偏移后到 1e8 量级时，1 厘米的接触细节
已经在 f64 的 ulp（1e8 处约 1.5e-8 m）边缘。

做法：把刚体位姿相对一个**近邻原点**存/算，而不是相对世界原点。成本是每次
一次减法（实测 0.85 ns，可忽略），收益是把「存储阶段」的损失整个消掉。

注意顺序：**必须存的时候就相对原点**。先算完绝对坐标再减原点没有用
（实测 4a 分支误差仍是 1.0，与完全不算一样）。

> **落地记录（2026-11-16）。** 已实现 `world_auto_recenter`（C ABI）与
> `PhysicsWorld::recenter` / `recenter_blockers`（`crates/mps-core/src/rapier/world.rs`）。
>
> - 平移所有刚体位姿；挂父体的碰撞体由父体派生，只平移独立碰撞体；
>   刚体中心 BVH 失效懒重建。速度/重力/积分参数是平移不变量，不动。
> - **显式拒绝**而不是半平移：世界含软体 / SPH 流体 / DEM 颗粒，或录制中，
>   返回 `ERR_UNSUPPORTED`。理由：这些子系统各自持有独立的绝对粒子坐标，
>   只移刚体会让它们与世界静默错位；录制存绝对位姿，中途 recenter 会让重演对不上。
>   这沿用了本仓库「显式失败优于静默错误」的一贯做法。
> - 守门测试 4 条（`crates/mps-test/src/rapier/world.rs`），其中一条直接量化收益：
>   在 `1e15` 处一个 `1/60 s`、`1 m/s` 的步进（0.0167 m）小于该量级 ulp（0.125 m），
>   60 步后位置**仍是 `1e15`**；recenter 后同样的 60 步正确前进约 1 m。
> - 副作用修正：`Dd` / `DdVec3` 曾因 `parse_deps` 泄漏进 `rigid_body.h`
>   （`typedef struct Dd Dd;`），已加 `[export] exclude` 挡掉，C 头文件只多了
>   新函数本身。
> - JNI 侧已绑定：`MPSNative.worldAutoRecenter(world, pivot, threshold, outOffset)`，
>   并用真实 JVM（JDK 17 + `mps.dll`）端到端验证了四条分支——阈值内不触发、
>   超阈值触发且 offset = `-pivot`、零阈值返回 `ERR_INVALID_ARGUMENT(2)`、
>   死句柄返回 `ERR_NOT_FOUND(3)`。顺带补齐了 `cosmosWorldRecenter` /
>   `cosmosWorldAutoRecenter`：这两个入口此前只在 Java fixture 与文档里出现，
>   `mps-jni` 里**没有实现**。

### 3. 乘加链：double-double —— **已落地（2026-11-16）**

double-double（`(hi, lo)` 两个 f64，约 106 位）是**纯值类型**：
`Copy + Send + Sync`、无堆分配、无大整数。这三点正是精确有理数缺的。

实现位置：`crates/mps-formula/src/math.rs` 的 `Dd` 与 `DdVec3`
（`KahanSum` / `KahanVec3` 旁边）。守门测试在
`crates/mps-test/src/rapier/math.rs`（6 条），速度矩阵在
`crates/mps-test/src/precision_ladder.rs`。

实测单算子成本（release，`precision_ladder_speed_matrix`）：

| 算子 | 对 f64 | 说明 |
| --- | ---: | --- |
| `Dd` mul | **5.4×** | 吞吐口径，独立操作 |
| `Dd` div | 20.5× | 吞吐口径 |
| `Dd` add | **27.7×** | **依赖链口径**（`s = s + x` 串行），受延迟限制，不是吞吐 |
| `Dd` sqrt | 67.2× | 含一次 Newton 迭代 |

**修正**：本 ADR 初稿写「加法 7.4×、乘法 5.7×」，那是更便宜的 `add_f64`
变体且无依赖链。真实 `Dd::add`（2 次 `two_sum` + 1 次 `quick_two_sum` +
归一化）在串行累加里是 27.7×。数字以仓库内速度为为准。

| 表示 | 有效精度 | 成本 | `Sync` | 能进热路径 |
| --- | --- | ---: | --- | --- |
| f64 | 53 位 | 1× | ✅ | ✅ |
| **double-double** | **~106 位** | **5.4–67×（视算子）** | ✅ | ✅ |
| 精确有理数 | 无界 | 4 000×+ | 部分 | ❌ |

**决定已变更：按用户要求先行落地类型与守门测试，但「哪些调用点换用」仍按模块
逐个评估。** 理由：类型本身零风险（纯值、无分配、有精确参考对照测试），
而替换调用点会有实际成本（乘法 5.4×、加法 27.7×），必须逐点证明收益。
这条保留了 ADR 初稿「不盲目全局替换」的意图。

### 4. 判定路径：不变

继续用 [ADR-0044](0044-precision-composition-strategy.md) 的 `i128` / `robust`。
浮点补偿方法对符号判定没有帮助——那类问题的正确解法是精确谓词。

## 后果

- 「无损精度」不是一个选项，是**四个不同阶段各自的选择**。把它当成
  「换一个更精确的类型」是这一轮最容易走错的地方。
- **最有价值的动作是第 2 条（浮动原点），不是引入任何库。** 它零依赖、
  零成本、消掉一整类损失。当前 `mps-core` 缺这个能力。
- double-double 是「热路径可用的更高精度」的正确答案，**类型已落地**（§3），
  但调用点替换仍逐点评估：乘法 5.4× 可以接受，加法 27.7× 在串行累加里要谨慎。
- 精确有理数仍然只在参考解层，理由不变（ADR-0042）。
- 已知未覆盖：`Dd` 是手写的（本仓库没有引入 crate），16 字节、`Copy`、
  `Send`、`Sync` 都有测试钉住；但它是**固定 106 位**，不提供任意精度。

## 复评触发条件

1. `mps-core` 的浮动原点落地后，如果仍有大坐标精度问题，才考虑第 3 条（DD）。
2. 若某条乘加链被实测证明 f64 误差超过该模块的断言容差，按模块引入 DD，
   并记录该模块的误差前后对比。
3. 若 `f128` 在 stable Rust 落地（当前没有），第 3 条整体重评——
   `f128` 有相同的 `Copy + Send + Sync` 性质但精度更高。
   **已评估：[ADR-0047](0047-rapier-f128-feasibility.md) 实测 f128 在 x86-64/aarch64
   是软浮点，36–68× f64，比 DD 慢 3–8 倍，且要 fork 五个上游 crate。**

## 相关代码

- `crates/mps-formula/src/math.rs`（`KahanSum` / `KahanVec3`，累加路径现状）
- `crates/mps-core/src/rapier/forces.rs`、`aerodynamics.rs`、`interaction.rs`（已覆盖的累加点）
- `crates/mps-cosmos/src/ffi.rs`（`cosmos_world_auto_recenter`，浮动原点的现有实现，第 2 条的参照）
- `crates/mps-test/src/precision_ladder.rs`（`lossless_methods_are_matched_to_the_stage_that_loses_precision`
  钉住四个阶段的误差归属）
- `docs/evidence/lossless-precision-methods.md`（全部实测数据与复现）
