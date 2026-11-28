# 0043 — 精确算术的替代品选型：分数存储可用，符号化开方需自建

## 背景

[ADR-0042](0042-hyperreal-availability-boundary.md) 判定 `hyperreal::Real` 不能进模拟热路径，
把它限制在参考解层。随后的问题是：**有没有别的 Rust 库能做到「分数存储 + 延迟运算 +
开方符号化」，从而绕开那三条障碍？**

实测后答案是「部分能，且方向与直觉相反」。数据在
[evidence/exact-arithmetic-alternatives.md](../evidence/exact-arithmetic-alternatives.md)。

## 决定

### 1. 分数存储：可用，但按用途分两个选择

| 用途 | 选择 | 理由 |
| --- | --- | --- |
| 参考解 / 解析解对照 | `hyperreal::Rational` | 实测最快的有理数（小整数特化、dyadic 快速路径），且 `Send + Sync` |
| 不想引入 hyperreal 时 | `num-rational::BigRational` | MIT/Apache 双许可，`Send + Sync`，但比 hyperreal 慢 2×（点积）到 9×（行列式谓词） |

两者都**只允许**出现在 `mps-test`。这条沿用 ADR-0042 的边界，不因换库而放宽。

### 2. 延迟运算：不引入通用 CAS

`symbolica` 是 Rust 生态里唯一成熟的通用 CAS，但许可证是 `non-standard`（商用需单独授权）；
`evalexpr` 是 AGPL-3.0。两者都排除。`egg` 是 egraph 重写引擎，不是数值类型。
`hyperreal::Real` 的惰性 `Computable` 已经是「延迟运算」里唯一许可证通顺的选择，
而它被 ADR-0042 的 `!Sync` 判据挡在热路径外。

**所以「延迟运算」这一层在本仓库没有可引入的候选，结论是「不做」。**

一个例外补记：[ADR-0044](0044-precision-composition-strategy.md) 实测发现 `robust`
（MIT/Apache）是「按需升级精度」在**几何谓词**领域的现成实现——用浮点展开做精确算术，
无大整数、无堆分配、`Sync`。它不是通用 CAS，但对「点在哪侧/是否退化」这类判定正好够用，
实测常规路径只贵 1.60×。通用 CAS 仍然不做，谓词这一层另见 ADR-0044。

### 3. 符号化开方：没有现成 crate，需要自建，且只建议在限定范围内自建

生态里**没有**成熟的多重根式 / 代数数库。`symbolica` 能做但许可证不通。
自建二次域 `a + b√k` 是可行的，实测行为：

- 3 维自点积 5 312 ns，**比 hyperreal 还慢**
- 但 `|v|²` 对 `v=(1,2,3)` 得到精确整数 14，**全程没求过一次开方**

即：符号化开方的价值不在「更快」，而在**让一类判定不需要浮点**——
距离比较、半径检验、归一化前的长度平方，都可以留在有理数域。

自建的门槛与边界（必须写进实现）：

- 只支持**同一 radicand** 的加减；`√5 + √2` 在固定二维域里表示不了。
- `√k · √k = k` 必须降阶，否则 radicand 无限增长。
- 除法需要有理化（乘共轭），f64 没有这一步。
- `size_of` = 160 字节，是 `f64` 的 20 倍。

**因此：符号化开方登记为「明确不做（现在）」，触发条件是 ADR-0042 的 P2 试点
真的找到 f64 判错的几何谓词。** 在那之前自建一个 160 字节的代数数类型是无靶心的投入。

### 4. 许可证作为独立判据（新增）

`malachite`（0.15）与 `rug`（1.30）都是 **LGPL-3.0**。本仓库产出被 Java
`System.load` 的 `cdylib`，静态链入 LGPL 代码的分发义务需要法务判断。
**默认排除**；若将来接受 LGPL，需单独 ADR 记录判断依据，不在本条里默认放行。

## 后果

- 三个需求里，**只有「分数存储」有可用且许可证通顺的现成库**；
  「延迟运算」和「开方符号化」在许可干净的 Rust 生态里没有现成答案。
- 修正一个常见直觉：**自建不会更快。** 实测裸 `BigRational` 3 043 ns、
  自建 `Surd` 5 312 ns，都慢于 hyperreal 的 1 491 ns。原因是 hyperreal 对小整数、
  dyadic、共享分母做了大量特化，而朴素实现每步都做完整 gcd。
  所以「嫌 hyperreal 慢就自己写一个」这条路是负收益。
- 「加大精度」这个原始诉求，本轮再次没有被满足，但**排除项**清楚了：
  换 crate 不解决增长问题（两种有理数实现都随步数变慢），
  换 CAS 不解决许可证问题。剩下的是算法路线，即 ADR-0042 的 P3。

## 与 ADR-0042 的关系

本条**修正** ADR-0042 的三处，不推翻它：

1. `!Sync` 判据的范围从「精确算术标量」收窄到「带惰性缓存的标量（`Real`）」。
   `Rational` / `BigRational` 都是 `Send + Sync`，Rayon 路径对它们是开放的。
2. 新增第四条判据：许可证。`malachite` / `rug` 的 LGPL 对 `cdylib` 分发是实质障碍。
3. 「自建更快」被实测否定；若要用，优先 hyperreal 的 `Rational`。

ADR-0042 的三条原始判据里，第 2 条（ABI 是 `double` 位模式）与
第 3 条（精确表示在定步长积分下增长）**不受本条影响，仍然独立成立**，
因为它们是关于「把精确标量放进模拟世界」的，与本条讨论的「用哪个库」正交。

## 相关代码

- `crates/mps-test/Cargo.toml`（唯一允许出现精确算术依赖的位置）
- `docs/evidence/exact-arithmetic-alternatives.md`（全部实测数据与复现）
- `docs/evidence/hyperreal-feasibility.md`（ADR-0042 的数据源，第 7 节有 probe 源码）
- `crates/mps-formula/src/math.rs`（现有 `KahanSum` / `KahanVec3`，P3 的起点）
