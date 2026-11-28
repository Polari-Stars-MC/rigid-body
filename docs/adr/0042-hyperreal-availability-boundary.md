# 0042 — hyperreal 的适用边界：参考解层可用，模拟热路径不可用

## 背景

目标是「加大精度」。当前仓库的数值底座是 [ADR-0001](0001-f64-rapier.md) 定死的 f64：
`rapier3d-f64` 后端、公式层 f64、C ABI 上 `double`、共享 arena 里逐字段 `f64` 位模式。
2026-11-13 的 [evidence/numeric-drift.md](../evidence/numeric-drift.md) 已经证明 f64 +
Kahan + 辛积子能把长弧漂移压到 `1e-9` 量级，但那是**算法**的功劳，不是位宽的。

`hyperreal` 0.13（精确有理数 + 惰性可计算实数 + 保守证书）看上去是「再来一档精度」的
直觉答案。本轮不改代码，只回答一个问题：**它该放在哪一层**。

三个候选位置，成本差三个数量级：

| 层 | 内容 | 每步调用量级 |
| --- | --- | --- |
| 模拟热路径 | `PhysicsPipeline::step` 里的接触求解、积分 | 1e5–1e8 次算子/秒 |
| 公式层 | `mps-formula` 的闭式求值 | 1e2–1e6 次/帧 |
| 参考解层 | 测试里的解析解对照、认证判定 | 1e0–1e4 次/测试 |

结论在下面「决定」。支撑它的实测数据在 [evidence/hyperreal-feasibility.md](../evidence/hyperreal-feasibility.md)，
那份文件记录了复现命令和全部数字，本 ADR 只引用结论。

## 决定

**`hyperreal` 只允许出现在参考解层（`mps-test`，dev-dependency）。**
它不进 `mps-formula` / `mps-core` / `mps-cosmos` / `mps-jni` 的任何依赖图，不进 C ABI，
不进 `rapier/` fork。这条线写进 [BOUNDARY.md](../BOUNDARY.md) 的依赖方向。

判据是四条**结构性**的，不是性能偏好：

1. **`Real` 不是 `Sync`。** 它内部有四个 `Cell` / `RefCell` 缓存
   （`PrimitiveApproxCache`、`Cache`、`BoundCache`、`ExactSignCache`），
   实测 `&[Real]` 无法跨线程共享。`mps-core` 的 `parallel` feature 和 rapier 的
   `parallel` 后端都建立在「共享 `&世界` / `&[f64]` 快照」上，这条直接撞墙。
   注意范围：[ADR-0043](0043-exact-arithmetic-alternatives.md) 实测确认
   `hyperreal::Rational`、`num-rational::BigRational` 都是 `Send + Sync`——
   撞墙的是 `Real` 这类**带惰性缓存**的标量，不是「精确算术」本身。
   所以参考解层可以用 `Rational`，只有 `Real` 被排除。
2. **ABI 是 `double` 位模式，不是标量类型。** `Vec3` 在 `rigid_body.h` 里是三个
   `double`，共享 arena 的刚体槽是逐字段 `f64` 偏移（`pos_x` 在 +8，`vel_x` 在 +32…）。
   把模拟标量换成 `Real` 等于重写 arena 布局 + `MPS_ARENA_VERSION` + 全部 Java fixture。
   这是 ABI 破坏，不是重构。
3. **精确表示在定步长积分下会增长。** 分两种动力学，后者才是物理引擎的真实形态：
   恒定加速度时分母可约、增长缓慢；但**位置依赖力**（`a = -GM/x²`）下每一步的分母
   被上一步平方放大，实测位宽**每步 ×3**（20 → 59 → 178 → 529 → 1587 → 4763 位，
   仅 6 步）。这不是「慢 N 倍」而是「几步之后算不动」。
   守门测试是 `crates/mps-test/src/precision_ladder.rs` 的
   `exact_accumulation_grows_without_bound`。换任何 crate 都改不掉这个形状。
4. **许可证。** 见 [ADR-0043](0043-exact-arithmetic-alternatives.md)：`malachite` 与 `rug`
   都是 LGPL-3.0，对本仓库这种被 Java 加载的 `cdylib` 是分发义务问题，默认排除。

同时明确**不做**的替代路线（避免下一轮重提）：

- 不做「`mps-formula` 全面换 `Real`」。理由同第 1、3 条，且公式层的 `_checked` API
  已经用 `FormulaError` 钉住了数值域，精度不是它当前的短板。
- 不做「双精度 + hyperreal 双跑，不一致就回退」。热路径上跑两份等于两份成本，
  且「不一致」在混沌系统里没有判据。

`hyperreal` 真正值得用的地方，是 f64 **做不到**而不是**做不准**的事：

- 认证比较（`certified_cmp_until`）：两个几乎相等的量在 f64 里不可判定，
  hyperreal 能给出「已证明」或「预算内未知」。这对拓扑决策（点是否在面内、
  两段是否相交）是质变，对位置积分不是。
- 精确有理数的**结构性**判定（`is_dyadic`、`exact_rational`、单位/零的证书），
  用来给测试写「逐位一致」以外的强断言。

## 变更计划

分四阶段，每阶段独立可发布，前一阶段不通过不进下一阶段。全部阶段都**不改**
现有 C ABI、不改 `rapier/` fork、不改 `MPS_ARENA_VERSION`。

### P0 — 冻结边界（先做，防止误用）

| 动作 | 落点 |
| --- | --- |
| 在依赖方向表里写明 `hyperreal` 只允许 `mps-test` | [BOUNDARY.md](../BOUNDARY.md)「依赖方向」 |
| 加守门测试：`mps-formula` / `mps-core` / `mps-cosmos` / `mps-jni` 的 `Cargo.toml` 不得出现 `hyperreal` | 新增 `crates/mps-test/src/rapier/dependency_boundary.rs`，按 `verify_module_mirror` 镜像到 `crates/mps-test/src/lib.rs` |
| 在 `docs/ROADMAP.md`「明确不做」加一行，指向本 ADR | [ROADMAP.md](../ROADMAP.md) |

判据：`cargo test -p mps-test dependency_boundary` 绿，且故意在
`crates/mps-formula/Cargo.toml` 加一行 `hyperreal` 时它必须红。

### P1 — 参考解层：把 hyperreal 当解析解的独立第二实现

类比 [ADR-0025](0025-riccati-bessel-mie.md)~[0033](0033-per-step-exact-integration.md)
那一批「解析解对照找出 5 个真 bug」的做法，但把 oracle 换成精确算术。

| 动作 | 落点 |
| --- | --- |
| `mps-test` 加 `hyperreal` dev-dependency（用 `Rational`，不用 `Real`——它是 `Sync` 的） | `crates/mps-test/Cargo.toml` |
| 给 3 个已有解析解对照补「精确有理数」版：Kepler 周期、Tsiolkovsky Δv、Bernoulli 压头 | `crates/mps-test/src/rapier/cross_validate.rs` |
| 每个对照断言两条：f64 版在文档容差内，精确版**逐位相等**（`Rational` 的 `==` 是精确的） | 同上 |

判据：`cargo test -p mps-test --lib cross_validate` 绿，且新增断言在把
`mps-formula` 对应函数故意改错 1 ulp 时必须红。

### P2 — 认证判定边界（本轮唯一可能产生用户可见精度收益的阶段）

只用在**分支决策**上，不用在数值累积上。

| 动作 | 落点 |
| --- | --- |
| 选 2 个几何谓词做试点：点-三角形包含、AABB 退化判定 | `crates/mps-test/src/rapier/query.rs` |
| 断言 f64 版在 `1e-15` 相对扰动下会给出**错误**结论，而 `certified_cmp_until` 给出 `Known` 或诚实的 `Unknown` | 同上 |
| 只有在 P2 证明「f64 真的判错」之后，才讨论是否在 `mps-core` 内引入「f64 快路径 + 精确回退」的两段式 | 届时另开 ADR，不并入本 ADR |

判据：`cargo test -p mps-test --lib query` 绿。**如果 P2 找不到 f64 判错的实例，
本阶段直接终止**——没有 bug 就不加依赖，这是本计划唯一允许「不做」的出口。

> **2026-11-16 更新：出口条件已触发，答案找到了。**
> `crates/mps-test/src/precision_ladder.rs` 的
> `f64_predicate_is_wrong_on_near_collinear_floats` 实测：
> 20 万个近共线三元组里 f64 判错 **69 381 个（34.69%）**，其中 63 676 个把非共线
> 报成 `0.0`；对照的 `robust::orient2d` 判错 **0 个**。
> 所以「f64 会判错」已是事实，不是待证。
> 但**结论落在 `robust` 而不是 hyperreal**：`robust` 常规 1.57×、最坏 ~13×，
> hyperreal `Real` 仍是 2 000×+ 且 `!Sync`。详见
> [ADR-0044](0044-precision-composition-strategy.md)。
> P2 原来的「精确回退」方案因此降级——实测近退化比例 34.69% 远超
> 0.038% 的回退预算，回退会几乎每次触发。

### P3 — 真正提精度的替代路线（与 hyperreal 无关，但要一起评估）

本 ADR 的实测数据说明：想要更高精度，性价比最高的不是换标量类型，是换误差控制。

| 候选 | 成本 | 预期收益 | 现状 |
| --- | --- | --- | --- |
| 全量 Kahan/Neumaier 补偿 | 每次算子多 2–4 次浮点运算 | 长弧漂移再降 1 个量级 | 部分已有（`math.rs` 的 `KahanSum`/`KahanVec3`），覆盖不全 |
| 接触求解的误差补偿 | 求解器内层 +30% 左右 | 堆叠稳定性（当前 8 层包络） | 未做 |
| double-double（`f64` 对表示 ~106 位） | 算子 ~3–5x，需自建类型 | 有效精度 +53 位，仍是纯值类型（`Copy`、`Sync`） | 未评估 |
| 更长的步长 + 高阶辛积子 | 算法改动 | [evidence/numeric-drift.md](../evidence/numeric-drift.md) 已证明有效 | 已有 Yoshida4/ForestRuth8 |

P3 的判据是单独的 ADR，不在本轮落地。本 ADR 只负责把「hyperreal ≠ 提精度」
这个结论钉住，避免 P3 被跳过。

## 后果

- 「加大精度」这个诉求**在本 ADR 里没有得到满足**，只被拆解清楚了：
  热路径不可用（结构性），参考解层可用（真收益）。
- 多一个 dev-dependency（`hyperreal` 0.13，`num-bigint` 传递依赖），
  只进 `mps-test`，不进 `cdylib`，所以 `mps.dll` / `libmps.so` 体积和启动时间不变。
- P0 的守门测试是本 ADR 的主要产出：它防止下一轮有人「顺手」把 `hyperreal`
  加进公式层，然后花三天发现 `Sync` 编译不过。
- 已知未覆盖：`Real` 的 `!Sync` 是当前版本的实现选择（`RefCell` 缓存），
  上游若改成线程安全缓存，第 1 条判据失效——但第 2、3 条仍然独立成立，
  结论不变。这一点写进证据文件，下次复评时先查它。

## 相关代码

- `crates/mps-test/Cargo.toml`（P1 唯一新增依赖的位置）
- `crates/mps-formula/src/math.rs`（现有 `KahanSum` / `KahanVec3`，P3 的起点）
- `crates/mps-core/src/rapier/shared_arena/mod.rs`（arena 的 `f64` 字段偏移，第 2 条判据）
- `crates/mps-formula/src/ffi/types/core.rs`（`Vec3 { x: f64, y: f64, z: f64 }`）
- `rapier/src/utils/mod.rs`（`SolverBlock = AutoF64x4` / `RawBlock = [Real; 4]`，SIMD 求解器）
