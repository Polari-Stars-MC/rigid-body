# 0047 — rapier 兼容 f128：门槛未过，排在「条件触发的备选」而不是实施队列

## 背景

[ADR-0046](0046-lossless-precision-stages.md) 的复评条件 3 提到「若 `f128` 在 stable
Rust 落地，整个成本表重测」。这条是把那句话落成可执行的评估与排期。

结论先行：**今天排不进实施队列，因为第 0 阶段门槛就没过；而且即使过了，
在 x86-64 / aarch64 上 f128 比 double-double 慢 3–8 倍，是负收益。**

全部实测与复现见 [evidence/f128-feasibility.md](../evidence/f128-feasibility.md)。

## 决定

### 1. 不修改 `rapier/`，不改 `parry/`

`f128` 不是「在 rapier 里加一个 feature」能解决的。它需要同时满足七层条件，
其中前四层今天都不成立（数据见证据文件）：

| 层 | 要求 | 现状 |
| --- | --- | --- |
| 语言 | `f128` 是 stable 类型 | ❌ **unstable**（E0658，issue #116909），需 nightly |
| 语言 | `f128` 有基本 trait（`Display`、`Copy`…） | ❌ 连 `Display` 都没实现 |
| 容器 | `num_traits::Float for f128` | ❌ 只有 f32/f64；**孤儿规则禁止外部补 impl** |
| 数学栈 | `simba::RealField` / `SimdRealField` 支持 f128 | ❌ 宏里只有 f32/f64 |
| 向量 | `glamx` 支持 f128 向量 | ❌ 只有 f32/f64 |
| SIMD | `SimdReal = WideF128x4` 存在 | ❌ `wide` 无 f128 lane，求解器靠 `transmute` 硬绑 4 lane |
| ABI | `double` → 128 位载荷 | ❌ `rigid_body.h` 是 `double`，arena 是 f64 位模式 |

### 2. 性能前提：f128 在目标平台是纯软浮点

x86-64 与 aarch64 **都没有 binary128 硬件**（x86 的 `long double` 是 80 位 x87，
不是 binary128）。Rust 的 `f128` 在这些目标上走 `compiler-builtins` 软浮点。

实测（用 `rustc_apfloat::ieee::Quad` 作等价代理，同为 IEEE binary128 软实现）：

| 实现 | 有效精度 | 加法 | 乘法 | 对 f64 |
| --- | --- | ---: | ---: | ---: |
| f64（硬件） | 53 位 | 5.69 ns / 8 次 | 1.41 ns | 1× |
| **double-double（硬件 f64 对）** | **~106 位** | — | — | **5.7–14.8×** |
| **binary128 / f128（软浮点）** | **113 位** | **389 ns / 8 次** | **51.7 ns** | **36.6–68.4×** |

**f128 用 3–8 倍于 DD 的代价，只换来 7 位额外精度（113 vs 106）。**
在当前目标平台上这是明确的负收益。

### 3. 改造成本：要 fork 五个上游 crate，不只是改 rapier

`Real` 在 parry 里就是 `pub use f64 as Real`，向量来自 `glamx`，SIMD 来自
`simba` 的 `WideF64x4`。所以要让 f128 走通，必须依次拿下：

```text
num-traits（Float/FloatCore，孤儿规则强制 fork）
   └── simba（RealField / SimdRealField / SimdValue；还要造 WideF128x4）
          ├── glamx（Vector3 / Pose3 / UnitQuaternion）
          └── nalgebra（Matrix / Isometry / UnitQuaternion）
                 └── parry（已 fork，需加 f128 变体）
                        └── rapier（已 fork，需加 f128 变体 + SIMD 标量回退）
```

## 排期（条件化）

按依赖顺序排，每阶段有**必须先过的门槛**；门槛不过就不进下一阶段。
工作量是**估算**，不是承诺；单位是「单人周」。

| 阶段 | 内容 | 估算 | 通过判据（不过就终止） |
| --- | --- | ---: | --- |
| **S0 门槛** | `f128` stable + 目标平台有硬件 binary128 + `num_traits::Float for f128` | **0（等待上游）** | `rustc` stable 下 `fn f(x: f128) -> f128` 无 feature 编译通过；`Display` 可用；`Float` 有 impl |
| S1 数学栈 | fork `num-traits` / `simba` / `glamx` / `nalgebra`，各加 f128 标量实现 | 4–8 周 | `Isometry3<f128>` 可构造并做变换；上游测试套件绿 |
| S2 parry | `parry3d-f128` 变体 + `f128` feature；344 文件、1559 处 `Real`、38 处 `SimdReal` | 2–4 周 | parry 自身测试绿；GJK/EPA 在退化输入上收敛 |
| S3 rapier | `rapier3d-f128` 变体 + **SIMD 标量回退**；248 文件、2009 处 `Real`、295 处 `SimdReal` | 4–8 周 | 堆叠稳定性测试绿；求解器精度不劣于 f64 版 |
| S4 ABI | 决定 f128 怎么过边界：降回 f64（精度白涨）或新增 128 位载荷通道 | 2–3 周 + 全部 Java fixture | 需独立 ADR + `MPS_ARENA_VERSION` 升级 |
| S5 性能验证 | 10k 体 dense step 实测 | 1 周 | 若慢于现状 2× 且无硬件加速 → **终止** |

**合计 13–24 单人周（约 3–6 人月）。** 且最可能的结局是 S5 终止——
因为 S2/S3 完成后，求解器每步的算子数是百万级，软浮点 36–68× 会把
84.6 ms/step 推到秒级。

### S3 是真正的硬骨头

求解器不是「换个类型别名」：它按 4-lane SoA 组织，并且直接
`core::mem::transmute::<[[SimdReal; 4]; 2], SimdSolverContact>` 假定布局。
`wide` 没有 f128 lane，所以只能：

- 把 `SIMD_WIDTH` 降到 1，改写全部 gather/scatter 与 block solver；或
- 自己实现一个 `WideF128x4` 包装（4 个 f128 的数组 + 逐 lane 软浮点），
  这会比标量还慢，且 `transmute` 的布局假设要重新验证。

两条都不是「小改」。

## 后果

- **`rapier/` 与 `parry/` 本轮不改。** 不改就意味着不需要重新同步 fork
  （[ADR-0008](0008-rapier-fork-sync-policy.md) 的补丁纪律继续有效）。
- 想要「比 f64 更准且能进热路径」，当前的正确答案是
  [ADR-0046](0046-lossless-precision-stages.md) §3 的 **double-double**：
  5.7–14.8×、零 fork、106 位精度。
- f128 唯一的翻盘条件是**硬件**：若目标平台出现 binary128 硬件
  （例如某些 POWER / 未来的 AVX512 扩展），第 2 节的成本表要重测，
  f128 可能一下子从 36× 变成 1–2×，那时 S0 门槛也会自然松动。
- 已知未覆盖：本评估没有实测 Rust nightly 的 `f128` 本身（本机无 nightly），
  用的是 `rustc_apfloat` 的 `Quad` 作等价代理。两者都是 IEEE binary128 的
  软件实现，成本量级可比；但**若将来 Rust 的 f128 后端改用硬件或更优的
  软实现，绝对值需要重测**——这条是 S0 门槛的一部分。

## 相关代码

- `rapier/parry/src/math/mod.rs`（`pub use f64 as Real`，第 3 节的根）
- `rapier/parry/src/lib.rs`（`SimdReal = simba::simd::WideF64x4`、`SIMD_WIDTH`）
- `rapier/src/utils/mod.rs`（`SolverBlock = AutoF64x4`、`RawBlock`、`transpose4`）
- `rapier/src/geometry/contact_pair.rs`（`transmute::<[[SimdReal; 4]; 2], _>`，S3 的硬骨头）
- `crates/mps-formula/src/ffi/types/core.rs`（`Vec3 { f64, f64, f64 }`，S4 的 ABI 面）
- `crates/mps-core/src/rapier/shared_arena/holes.rs`（f64 位模式槽，S4 的 arena 面）
- `docs/evidence/f128-feasibility.md`（全部实测与复现）
