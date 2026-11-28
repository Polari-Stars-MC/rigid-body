# rapier 兼容 f128 的可行性实测（ADR-0047 的数据源）

> 采集日期：2026-11-16。环境：`rustc 1.98.1` stable（`stable-x86_64-pc-windows-gnu` /
> `stable-x86_64-pc-windows-msvc`），**本机无 nightly**。
> 本文件是 [ADR-0047](../adr/0047-rapier-f128-feasibility.md) 的数据源。

## 0. 复现

```powershell
# 1. f128 在 stable 上不可用（预期失败）
cargo build --manifest-path target/tmp/f128check/Cargo.toml

# 2. binary128 软浮点成本（rustc_apfloat 作等价代理）
cargo run --release --manifest-path target/tmp/f128cost/Cargo.toml

# 3. 生态支持扫描
$reg = "$env:CARGO_HOME\registry\src\index.crates.io-*"
Select-String -Path "$reg\simba-*\src\real.rs" -Pattern "impl_real!\("
Select-String -Path "$reg\num-traits-*\src\float.rs" -Pattern "impl Float for"
Select-String -Path rapier/parry/src/math/mod.rs -Pattern "pub use .* as Real"
```

## 1. 语言层：`f128` 是 unstable，且 trait 面不全

`fn main() { let x: f128 = 1.0; }` 在 stable 上的实际报错：

```text
error[E0658]: the type `f128` is unstable
 --> src\main.rs:2:12
  = note: see issue #116909 <https://github.com/rust-lang/rust/issues/116909>
error[E0277]: `f128` doesn't implement `std::fmt::Display`
```

两条都是硬阻塞：

1. `E0658` = 需要 nightly。本机 `rustup toolchain list` 只有两个 stable，没有 nightly。
   `rapier/Cargo.toml` 的 `rust-version = "1.86"`，CI 也跑 stable。
2. 连 `Display` 都没实现，说明 trait 面远未完成——`num-traits` 要的
   `Float`/`FloatCore` 更不可能有。

## 2. 孤儿规则：`num_traits::Float for f128` 外部补不了

`num-traits` 的实现只有：

```text
float.rs:801   impl FloatCore for f32
float.rs:863   impl FloatCore for f64
float.rs:2083  impl Float for f32
float.rs:2129  impl Float for f64
```

搜 `f128` 无命中。而 `Float` 是外部 trait、`f128` 是外部类型，
**在 `mps-*` 里写 `impl Float for f128` 违反孤儿规则**。

所以要让 nalgebra 的泛型约束（`T: RealField` ⟹ `T: Float`）接受 f128，
必须 **fork `num-traits`**。这是第 1 个新增 fork。

## 3. 数学栈：`RealField` 只认 f32/f64

`simba/src/real.rs` 的实现全部经由宏，调用点是显式列表：

```text
impl_real!(f32, f32, Float, Float; f64, f64, Float, Float);
impl_real!(f32, f32, f32, f32; f64, f64, f64, f64);
impl_real!(f32, f32, libm_force_f32, libm_force_f32; f64, f64, libm_force, libm_force);
```

没有 f128 分支。`RealField` / `SimdRealField` 是 rapier 泛型求解器的上界，
没有 impl 就意味着**泛型代码一行都编译不过**。

`glamx` 的向量/位姿类型同样只有 f32/f64（`lib.rs` 23 处、`pose3.rs` 20 处
f32/f64 引用，无 f128）。

## 4. parry 的 `Real` 就是一个 primitive 别名

`rapier/parry/src/math/mod.rs`：

```rust
#[cfg(feature = "f64")]  pub use f64 as Real;
#[cfg(feature = "f32")]  pub use f32 as Real;
#[cfg(feature = "f64")]  pub use glamx::{Vector3, ...};
```

所以「加 f128」= 再加一个 `#[cfg(feature = "f128")] pub use f128 as Real;`
**加上** glamx 得有 f128 向量、`Int` 得有 f128 对应的整数类型（f64 用 `i64`，
f128 该用 `i128`？这会牵动 `parry` 里所有 `Int` 用法）。

## 5. SIMD：求解器硬绑 4 lane，`wide` 没有 f128 lane

`rapier/parry/src/lib.rs`：

```rust
#[cfg(feature = "f64")]  pub use simba::simd::{WideBoolF64x4 as SimdBool, WideF64x4 as SimdReal};
pub const SIMD_WIDTH: usize = 4;
```

`rapier/src/utils/mod.rs`：

```rust
pub(crate) type SolverBlock = simba::simd::AutoF64x4;
pub(crate) type RawBlock = [Real; 4];
```

`rapier/src/geometry/contact_pair.rs` 直接对 SIMD 类型做布局级 `transmute`：

```rust
core::mem::transmute::<[[SimdReal; 4]; 2], SimdSolverContact>([soa0, soa1])
core::mem::transmute::<[[SimdReal; 4]; 3], SimdSolverContact>([soa0, soa1, soa2])
```

`wide` crate 只有 `f32x4`/`f64x4` 一类，没有 `f128x4`。所以 f128 只能：
把 `SIMD_WIDTH` 降到 1 并重写全部 gather/scatter + block solver，
或者自造 `WideF128x4`（4 个 f128 的数组逐 lane 软浮点，比标量还慢）。

## 6. 规模：要动的面

| 位置 | 文件数 | `Real` | `SimdReal` |
| --- | ---: | ---: | ---: |
| `rapier/src` | 248 | 2 009 | 295 |
| `rapier/parry/src` | 344 | 1 559 | 38 |

合计 592 个文件、3 568 处 `Real`、333 处 `SimdReal`。

## 7. 成本：binary128 软浮点比 double-double 慢 3–8 倍

x86-64 与 aarch64 都**没有 binary128 硬件**（x86 的 `long double` 是 80 位 x87）。
Rust `f128` 在这些目标上走 `compiler-builtins` 软浮点。
本机无 nightly 无法直接测 `f128`，用 `rustc_apfloat::ieee::Quad`（同为
IEEE binary128 软实现）作等价代理：

| 项 | 实测 | 对 f64 |
| --- | ---: | ---: |
| `f64` add ×8 | 5.69 ns | 1× |
| `f64` mul | 1.41 ns | 1× |
| **binary128 add ×8** | **389.0 ns** | **68.4×** |
| **binary128 mul** | **51.7 ns** | **36.6×** |
| `Quad::from_u128`（仅构造） | 11.9 ns | 8.5× 一次 f64 mul |

参照上一轮 `precision_ladder_speed_matrix` 的手写 double-double：
**加法 7.4×、乘法 5.7×**。

即：**f128 用 3–8 倍的代价，只多 7 位精度（113 vs 106）。**

## 8. 精度对比

| 表示 | 尾数位 | 十进制有效位 | 需要 fork | 成本 |
| --- | ---: | ---: | ---: | ---: |
| f64 | 53 | ~15.95 | 0 | 1× |
| double-double | ~106 | ~31.9 | 0 | 5.7–14.8× |
| binary128 / f128 | 113 | ~34.0 | **5 个 crate** | 36.6–68.4× |

f128 多出来的 7 位在物理仿真里没有可观测意义——f64 的 15.95 位十进制已经
远超任何物理量的测量精度，真正的瓶颈是累积误差（ADR-0046 §2A）和
存储期坍缩（§2C），而那两者的解法是补偿求和与浮动原点，不是加尾数位。

## 9. 复评触发条件

按优先级：

1. **硬件**：目标平台出现 binary128 硬件（POWER、或未来 AVX512 扩展）。
   这会把 36–68× 变成 1–2×，f128 才可能翻身。
2. **语言**：`f128` 在 stable 落地且 trait 面补齐（至少 `Display` + `num-traits::Float`）。
3. **upstream**：`simba` / `glamx` / `nalgebra` 任一原生支持 f128，可少 fork。
4. 即便 1–3 全满足，S5 性能门槛（慢于现状 2× 则终止）仍然独立存在。

**任一条变化就重跑第 0 节的三条命令，并重测第 7 节的绝对值。**
