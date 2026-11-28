# hyperreal 可行性实测（ADR-0042 的数据源）

> 采集日期：2026-11-16。环境：Windows 11，`stable-x86_64-pc-windows-gnu`，rustc 1.98.1，
> `hyperreal` 0.13.0（crates.io），`cargo build --release`，opt-level 3。
> 全部数字由三个一次性 probe 程序直接输出，未手工调整。probe 源码见本文件第 7 节，
> 复核时照抄即可重建；它们**不进仓库**（没有 `hyperreal` 依赖，见
> [BOUNDARY.md](../BOUNDARY.md) 的依赖方向）。

本文件是 [ADR-0042](../adr/0042-hyperreal-availability-boundary.md) 的证据源。
ADR 只引用结论，这里记原始数据和复现命令。

## 0. 复现

在一个仓库外的临时目录建独立 workspace（**不要**放进本仓库的 `members`，
否则 `mps-test` 之外也会解析到 `hyperreal`）：

```powershell
mkdir C:\tmp\hyperreal-probe\src\bin
# 写入下面的 Cargo.toml 与 src\*.rs（第 7 节）
cd C:\tmp\hyperreal-probe
cargo run --release --bin hyperreal-probe    # 第 2 节的算子成本
cargo run --release --bin growth_probe2      # 第 3 节的增长曲线
cargo build --release --bin sync_probe       # 预期失败：Real 非 Sync
cargo build --release --bin share_probe      # 预期失败：&[Real] 不能跨线程
```

后两条是**反向**测试：它们必须编译失败，失败信息就是结论本身。

## 1. 类型尺寸

| 类型 | `size_of` |
| --- | ---: |
| `f64` | 8 字节 |
| `Rational` | 56 字节 |
| `Real` | **232 字节** |
| `Option<Real>` | 232 字节（无 niche，`Option` 不省空间） |

一个刚体位姿是 `Vec3`(24 B) + `Quat`(32 B) + 速度 6×8 B ≈ 104 字节。
换成 `Real` 位姿是 7 × 232 B ≈ 1.6 KB，**15 倍**。arena 的槽位 stride 目前是 96 B
（`docs/cosmos-arena.md`），按 `Real` 铺开就是每个槽 2 KB 以上，
`MAX_ARENA_BODIES = 1_000_000` 的上限会直接撞穿 `MAX_ARENA_TOTAL_BYTES = 256 MiB`。

## 2. 每次算子的成本（release，实测）

| 操作 | 中位耗时 | 对 f64 的比值 |
| --- | ---: | ---: |
| `f64` 3 维点积 | 0.76 ns | 1× |
| `Real::try_from(f64)` + `to_f64_lossy` | 147 ns | 194× |
| `Real` 3 维点积（每次重新 import 操作数） | 1753 ns | **2316×** |
| `Real` 3 维点积（操作数复用） | 1491 ns | **1970×** |
| `Real` 乘法（小整数操作数） | 182 ns | 239× |
| `Real` 加法（小整数操作数） | 268 ns | 353× |
| `Rational` 加法（两个 dyadic） | 223 ns | 293× |
| `Real` 开方 → f64 | 651 ns | — |
| `f64` 开方 | 1.58 ns | 412× |
| `Real` 正弦 → f64 | 3149 ns | — |
| `f64` 正弦 | 7.79 ns | 404× |
| `Real` 克隆（`pi`） | 84.8 ns | — |
| `Real` `certified_cmp_until(-128)` | 921 ns | — |

关键读法：`Real` **复用操作数**也只比冷路径快 1.17 倍（1753 → 1491 ns），
说明成本不在 import/export，而在算子本身。这一点让「热路径上只偶尔回退到精确」
这种混合设计也不成立——回退一次就是 2000 倍。

## 3. 定步长积分下精确表示会增长

场景：`v += a·dt; x += v·dt`，`dt = 1/60`，`a = -981/100`（也就是 -9.81 m/s²），
起点静止，跑 1e6 步。`Rational` 的分子/分母是私有的，所以用 `Display` 宽度作规模代理
（它打印完整精确分数）。

| 步数 | Display 宽度（字符） | 该段 ns/步 |
| ---: | ---: | ---: |
| 1 | 10 | 63 000 |
| 100 | 11 | 1 833 |
| 1 000 | 11 | 2 053 |
| 10 000 | 11 | 2 623 |
| 100 000 | 13 | 2 770 |
| 1 000 000 | 15 | 2 961 |

总计 3.27 s 跑 1e6 步（平均 3266 ns/步）。同循环 f64 版：0.002 s（1.69 ns/步）。

两个结论：

1. **宽度单调增长且没有平台。** 10 → 15 位还在涨。子步、接触冲量、旋转归一化会
   再叠上去，实际增长比这个玩具循环更快。
2. **每步成本随宽度上升**（1833 → 2961 ns/步），因为大整数有理数的 gcd 约分是
   `O(bits²)` 量级。f64 是常数成本。这是「越来越慢」，不是「慢一个固定倍数」。

补充对照：如果增量的分母能约掉（`v` 恒定、`3/60 = 1/20`），宽度会稳定在个位数，
1e6 步 0.83 s（834 ns/步）。所以增长不是必然的——但它依赖「分母一直可约」，
而真实积分里速度每步都变，约不掉。这也是为什么热路径不能用它做保底方案。

## 4. `Real` 不是 `Sync`（硬约束）

`sync_probe` 的编译错误（预期失败，这就是结果）：

```text
error[E0277]: `Cell<hyperreal::real::arithmetic::PrimitiveApproxCache>` cannot be shared between threads safely
error[E0277]: `RefCell<hyperreal::computable::node::Cache>` cannot be shared between threads safely
error[E0277]: `RefCell<hyperreal::computable::node::BoundCache>` cannot be shared between threads safely
error[E0277]: `RefCell<hyperreal::computable::node::ExactSignCache>` cannot be shared between threads safely
```

源码依据（`hyperreal-0.13.0/src`）：

```text
computable/node.rs:447   static SHARED_CONSTANT_CACHES: RefCell<Vec<Cache>>
computable/node.rs:463   pub(crate) cache: RefCell<Cache>
computable/node.rs:465   pub(crate) bound: RefCell<BoundCache>
computable/node.rs:467   pub(crate) exact_sign: RefCell<ExactSignCache>
real/arithmetic.rs:961   pub(super) primitive_approx_cache: Cell<PrimitiveApproxCache>
```

`share_probe` 进一步证明影响面：`&[Real]` 无法跨线程共享，而 `&[f64]` 可以。
仓库里受影响的路径：

- `mps-core` 的 `parallel` feature（Rayon 逐体力 / 成对力，共享 `&PhysicsWorld`）
- `mps-cosmos` 的 `explicit_substep` 3.5 段（`kahan_src_buf` 按 task 序号跨线程读）
- `rapier` 的 SIMD 求解器（`SolverBlock = simba::simd::AutoF64x4`）

`Rational` 是 `Send + Sync` 的（`sync_probe` 里对它的两行断言通过）。所以**如果**只在
参考解层用 `Rational`，第 4 条不阻碍；阻碍的是 `Real`。ADR-0042 的 P1 因此只批 `Rational`。

## 5. 与现有精度的对照

这些数字说明「为什么现在够用、以及缺的是什么」：

| 已有证据 | 数值 | 出处 |
| --- | --- | --- |
| L4 平动点 1M 步角分离漂移 | 0.009° | [numeric-drift.md](numeric-drift.md) §3.1 |
| 环月 1M 步 \|Δa\|/a 峰值 | 4.7e-9 | [numeric-drift.md](numeric-drift.md) §3.2 |
| 高椭圆轨道 Kahan vs Verlet | 低 10× 以上，< 1e-9 | [numeric-drift.md](numeric-drift.md) §1.1 |
| 录制重演 600 步 | 逐位一致 | [numeric-drift.md](numeric-drift.md) §6 |
| 堆叠稳定包络（4 迭代） | 8 层 | [numeric-drift.md](numeric-drift.md) §2.1 |

即：**长弧能量/根数漂移已经由算法压住**，不是位宽问题。真正没被钉住的是
**分支谓词的判错**（`docs/ROADMAP.md`「还开着」第 6 条：正确性没有下界），
而那才是 `certified_cmp_until` 值钱的地方——也是 ADR-0042 P2 的试点目标。

## 6. 复评触发条件

本文件的结论**会过期**。复评前先查这三条，任一条变了就重跑第 1–4 节：

1. `hyperreal` 的 `Real` 是否仍是 `!Sync`（缓存容器从 `RefCell` 换成线程安全容器）。
   若是，ADR-0042 判据 1 失效。
2. `Real` 的 `size_of` 是否降到接近 `f64`（当前 232 B）。
3. 大整数有理数的约分是否换成「延迟约分 + 共享分母」调度，使第 3 节的宽度不再增长。
   upstream `PERFORMANCE.md` 记录了大量这类优化（Bareiss 延迟归一化、共享分母点积），
   所以这条最可能变。

即使三条全变，ADR-0042 判据 2（ABI 是 `double` 位模式 + arena 偏移）仍然独立成立：
换模拟标量类型是 ABI 破坏，需要 `MPS_ARENA_VERSION` 升级和全部 Java fixture 重跑，
不是「换个 crate」能做掉的。

## 7. probe 源码（产生上面全部数字的那几段）

`Cargo.toml`：

```toml
[package]
name = "hyperreal-probe"
version = "0.0.0"
edition = "2024"

[workspace]

[dependencies]
hyperreal = "0.13.0"

[profile.release]
opt-level = 3
```

`src/bin/sync_probe.rs` —— 第 4 节四条 `Sync` 断言的来源（**必须编译失败**）：

```rust
use hyperreal::{Rational, Real};

fn assert_send<T: Send>() {}
fn assert_sync<T: Sync>() {}

fn main() {
    assert_send::<f64>();
    assert_sync::<f64>();
    assert_send::<Rational>();  // 通过
    assert_sync::<Rational>();  // 通过
    assert_send::<Real>();      // 通过
    assert_sync::<Real>();      // 失败：Cell / RefCell 缓存
}
```

`src/bin/share_probe.rs` —— 证明 `&[Real]` 不能跨线程，而 `&[f64]` 可以：

```rust
use hyperreal::Real;

fn main() {
    let owned_f64: Vec<f64> = vec![1.0, 2.0, 3.0];
    std::thread::scope(|s| {
        let r = &owned_f64;
        s.spawn(move || { assert_eq!(r.len(), 3); }).join().unwrap();
    });

    let owned_real: Vec<Real> = vec![Real::one(), Real::zero()];
    std::thread::scope(|s| {
        let r = &owned_real;           // <-- 这里编译失败
        s.spawn(move || { assert_eq!(r.len(), 2); }).join().unwrap();
    });
}
```

`src/bin/growth_probe2.rs` —— 第 3 节增长曲线的来源：

```rust
use hyperreal::Rational;
use std::time::Instant;

fn main() {
    let dt = Rational::fraction(1, 60).unwrap();
    let a = Rational::fraction(-981, 100).unwrap();
    let (mut x, mut v) = (Rational::zero(), Rational::zero());
    let mut log_at = 1u64;
    let t0 = Instant::now();
    let mut last_t = t0;
    let limit = 1_000_000u64;

    for step in 1..=limit {
        v = &v + &(&a * &dt);
        x = &x + &(&v * &dt);
        if step == log_at {
            let now = Instant::now();
            println!(
                "{step:>10} {:>10} {:>12.1} {:>16.1}",
                format!("{x}").len(),
                (now - last_t).as_secs_f64() * 1000.0,
                (now - last_t).as_nanos() as f64 / log_at as f64,
            );
            last_t = now;
            log_at *= 10;
        }
    }

    let total = t0.elapsed().as_secs_f64();
    println!("amortised per step = {:.0} ns", total * 1e9 / limit as f64);
}
```

第 2 节的算子成本用同一套 `Instant` + `black_box` 计时包装，逐个测
`f64` 点积 / `Real` 点积（冷热两版）/ `Real` 乘加 / `Rational` 加 /
`Real` 开方与正弦 / `Real` 克隆 / `certified_cmp_until`。
测法注意两点，否则数字不可比：

- 每项先跑 `iters/20` 次预热，再计时。
- 用 `black_box` 包住操作数**和**返回值，否则优化器会把整段折叠成常量。

