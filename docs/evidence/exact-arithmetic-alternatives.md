# 精确算术的方案选型：分数 / 延迟运算 / 符号化开方

> 采集日期：2026-11-16。环境同 [hyperreal-feasibility.md](hyperreal-feasibility.md)。
> 本文件是 [ADR-0043](../adr/0043-exact-arithmetic-alternatives.md) 的数据源。
> 问题：除了 hyperreal，Rust 生态里还有哪些能做到「分数存储 + 延迟运算 + 开方符号化」，
> 它们能不能绕开 hyperreal 的三个结构性障碍。

## 0. 先看许可证（这一步就砍掉一半候选）

| crate | 最新版 | 许可证 | 可用性 |
| --- | --- | --- | --- |
| `hyperreal` | 0.13.0 | Apache-2.0 | ✅ 可用 |
| `num-rational` + `num-bigint` | 0.4.2 / 0.4.x | MIT OR Apache-2.0 | ✅ 可用 |
| `dashu` | 0.6.2 | MIT OR Apache-2.0 | ✅ 可用 |
| `astro-float` | 0.9.6 | MIT | ✅ 可用 |
| `malachite` / `malachite-q` | 0.15.0 | **LGPL-3.0-only** | ⚠️ 见下 |
| `rug`（绑定 GMP/MPFR） | 1.30.0 | **LGPL-3.0+** | ⚠️ 见下 |
| `symbolica` | 3.0.2 | **non-standard** | ❌ 商用需单独授权 |
| `evalexpr` | 14.0.0 | **AGPL-3.0-only** | ❌ |

**`malachite` 与 `rug` 是 LGPL-3.0。** 本仓库产出的是被 Java 宿主 `System.load` 的
`cdylib`（`mps.dll` / `libmps.so`）。LGPL 对动态链接有豁免空间，但「静态链进
`cdylib`」和「许可条款是否要求提供可替换的目标文件」需要法务判断，不是工程决定。
本文件的性能数字仍然列了它们，但**默认推荐里排除**——除非明确接受 LGPL。

`symbolica` 的 `non-standard` 与 `evalexpr` 的 AGPL 直接排除，不再讨论。

## 1. 三个需求分别在生态里的对应物

用户要的三件事不是同一个 crate 能全包的：

| 需求 | 生态里是什么 | 代表 |
| --- | --- | --- |
| **分数存储** | 精确有理数 | `num-rational::BigRational`、`dashu`、`malachite-q`、`hyperreal::Rational` |
| **后运算逻辑**（延迟求值） | 表达式图 / egraph / 计算机代数 | `hyperreal::Real`/`Computable`、`symbolica`、`egg`、`exmex` |
| **开方存储**（不求出数值） | 代数数域（二次域 / 多重根式） | **无成熟 crate**，需自建或用 CAS |

关键事实：**「开方符号化」在 Rust 生态里没有现成的通用库。**
`symbolica` 能做但许可证不通；`egg` 是 egraph 重写引擎，不是数值类型；
其余都是「立即求值」。所以这一项要么自建二次域类型，要么放弃。

## 2. 实测：`Send + Sync`（hyperreal 的致命伤，替代品是否也中招）

| 类型 | `Send` | `Sync` |
| --- | --- | --- |
| `f64` | ✅ | ✅ |
| `hyperreal::Rational` | ✅ | ✅ |
| `hyperreal::Real` | ✅ | ❌（`Cell`/`RefCell` 缓存） |
| `num_rational::BigRational` | ✅ | ✅ |
| `num_bigint::BigInt` | ✅ | ✅ |
| 自建 `Quad` / `Surd`（见第 4 节） | ✅ | ✅ |

复现：`assert_send_sync::<T>()` 对前六个逐个实例化，编译通过即证明。
`hyperreal::Real` 是唯一失败的。

**结论：`Sync` 问题只在 hyperreal 的 `Real`，不在「精确算术」这个概念本身。**
`num-rational` 和自建类型都是 `Send + Sync`，所以 Rayon 并行路径对它们是开放的。
这修正了 ADR-0042 判据 1 的适用范围——那条只针对 `Real`，不针对 `Rational`。

## 3. 实测：每次算子的成本

同样是 3 维点积，`release`，操作数复用（不算 import/export）：

| 实现 | ns/op | 对 f64 的倍数 |
| --- | ---: | ---: |
| `f64` | 0.76 | 1× |
| `hyperreal::Real` | 1 491 | 1 970× |
| `num-rational::BigRational` | 3 043 | 4 000× |
| 自建 `Surd`（含符号化 sqrt） | 5 312 | 7 000× |

**注意方向：`num-rational` 比 hyperreal 慢一倍，自建 surd 更慢。**
hyperreal 之所以「快」，是因为它对小整数/dyadic 做了大量特化（`u128` 原生路径、
共享分母点积、延迟约分）。裸 `BigRational` 每个算子都做完整 gcd 约分，所以更慢。

这条打掉一个常见直觉：「自己写一个简单有理数类型会比现成的快」。反了。

## 4. 「开方存储」到底能省什么、不能省什么

自建二次域 `a + b√k` 的实测（`surd_probe`）：3 维自点积 5 312 ns。
**它比 hyperreal 还慢**，因为多了 `k` 这个分支和大整数乘法。

但它有一个 f64 和 hyperreal 都给不了的性质：

```text
|v|^2 对 v = (1,2,3)  ⇒  精确整数 14，全程没有求过一次开方
```

也就是说：**需要「平方量」的判定（距离比较、半径检验、法线归一化前的长度）
可以完全留在有理数域，开方只作为最后一步的可选投影。**
这是符号化开方的真正价值——不是让每次运算更快，而是**让一类判定不需要浮点**。

代价与边界：

- 只支持**同一个 radicand** 的加减（`√5 + √2` 在固定二维域里表示不了）。
  一般情形需要多重根式或 CAS，复杂度跳到另一个量级。
- 乘除法要处理 `√k·√k = k` 的降阶，否则 radicand 会无限增长。
- 除以 `a + b√k` 需要有理化（乘共轭），这是 f64 没有的额外步骤。
- `size_of::<Quad>()` = 160 字节（两个 `BigRational` + 一个 `BigInt`），
  是 `f64` 的 20 倍。

## 5. 累计增长：精实现的对比

同一场景（`v += a·dt; x += v·dt`，dt=1/60，a=-981/100，1e6 步）：

| 实现 | 分子位数 起点→终点 | 每步成本 | 总量 |
| --- | --- | ---: | ---: |
| f64 | 固定 53 位 | 1.7 ns | 0.002 s |
| `hyperreal::Rational` | 10 → 15 位（Display 代理） | 1.8 µs → 3.0 µs（**上升**） | 3.27 s |
| `num-rational::BigRational` | 7 → 32 位 | 3.2 µs → 4.4 µs（**上升**） | 4.91 s |

两者都**随步数变慢**，没有平台。`num-rational` 的分子位数涨得更快（32 位 vs 15 位），
因为 hyperreal 有小整数特化和更强的早期约分。

这条独立于实现选择：**精确有理数在定步长积分里都会增长。**
换 crate 解决不了，只有「换算法」或「限制累积量」能解决。

## 6. 推荐矩阵

按场景分，不是按 crate 分：

| 场景 | 推荐 | 理由 |
| --- | --- | --- |
| 热路径数值累积 | **f64 + Kahan/补偿**（现有做法） | 唯一常数成本；[numeric-drift.md](numeric-drift.md) 已证 1e-9 够用 |
| 参考解 / 解析解对照 | `hyperreal::Rational` 或 `num-rational::BigRational` | 都 `Send+Sync`；hyperreal 的 `Rational` 更快且有小整数特化 |
| 分支谓词（点在内/相交） | `hyperreal` 的 `certified_cmp_until` | 唯一能给出「已证明/未知」的；`num-rational` 只能精确算，不能证 |
| 需要精确平方量的几何判定 | 自建 `Surd`（二次域） | 没有现成 crate；值得做但要限定在同一 radicand |
| 通用 CAS（符号化简、方程求解） | 不建议引入 | `symbolica` 许可证不通，其余不是数值类型 |

## 7. 对 ADR-0042 的三处修正

1. **判据 1 的范围收窄**：`!Sync` 只对 `hyperreal::Real` 成立，`Rational` 和
   `num-rational::BigRational` 都是 `Send + Sync`。原 ADR 写「精确算术标量撞墙」
   过宽，应改为「`Real` 这类带惰性缓存的标量撞墙」。
2. **新增许可证判据**：`malachite` / `rug` 的 LGPL 对 cdylib 分发是实质障碍，
   应在 ADR 里作为第四条判据，而不是只在性能表里比。
3. **「自建更快」是错的**：实测 `num-rational` 和自建 `Surd` 都比 hyperreal 慢。
   若最终要用，优先用 hyperreal 的 `Rational` 而非自建。

## 8. 复现

```powershell
# 独立 workspace，同样不要进根 members
cd C:\tmp\exact-probe
cargo run --release                    # Send/Sync + BigRational 成本 + 增长曲线
cargo run --release --bin surd_probe   # 符号化开方的成本与 |v|^2 精确性
```

`Cargo.toml` 依赖：`num-rational = { version = "0.4", features = ["num-bigint"] }`、
`num-bigint = "0.4"`、`dashu = "0.4"`（最后一项只用于对比，未实际参与计时）。

`Quad` / `Surd` 的源码见 `surd_probe.rs` 顶部：核心是保持
`(coeff, radicand)` 不求出数值，并在同 radicand 时合并系数。
这是最小可验证原型，**不是**可直接投产的实现（缺有理化、缺 radicand 约简、
缺多根式支持）。
