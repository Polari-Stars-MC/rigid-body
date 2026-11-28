# 惰性共享精确值实测（ADR-0045 的数据源）

> 采集日期：2026-11-16。环境同 [hyperreal-feasibility.md](hyperreal-feasibility.md)。
> 本文件是 [ADR-0045](../adr/0045-lazy-shared-exact-values.md) 的证据源。
>
> 问题：能不能「先不算，需要时算一次，然后多线程共享读值」？
> 答案：能，但容器选错会从「锁自由」退化成「35 倍串行」。

## 0. 复现

权威数据来自仓库内测试（不是临时探针）：

```text
cargo test -p mps-test --release --lib -- precision_ladder --ignored --nocapture --test-threads=1
```

守门测试（确定性断言，不需 release）：

```text
cargo test -p mps-test --lib precision_ladder::tests::lazy_exact_value_is_computed_once_and_shared_lock_free
```

## 1. 编译期约束：哪些容器装得下 `Real`

这一节**只能**用「能不能编译」证明，写不出运行时断言。
被验证的断言是 `fn assert_sync<T: Sync>() {}` 的实例化。

| 容器 | 结果 | 编译器给的原因 |
| --- | --- | --- |
| `OnceLock<Real>` | ❌ 失败 | `Cell<PrimitiveApproxCache>` cannot be shared between threads safely |
| `RwLock<Real>` | ❌ 失败 | 同上（`Sync` 要求 `T: Send + Sync`） |
| `Mutex<Real>` | ✅ 通过 | `Sync` 只要求 `T: Send` |
| `OnceLock<BigInt>` | ✅ 通过 | — |
| `OnceLock<BigRational>` | ✅ 通过 | — |
| `OnceLock<u64>` / `AtomicU64` | ✅ 通过 | — |

`Real` 内部的四个 `Cell`/`RefCell` 缓存（`PrimitiveApproxCache`、`Cache`、
`BoundCache`、`ExactSignCache`）是 `!Sync` 的根源，见
[hyperreal-feasibility.md](hyperreal-feasibility.md) §4。

**结论：`Real` 想跨线程只能进 `Mutex`。`OnceLock` 和 `RwLock` 直接编译不过。**

## 2. 单线程读取成本（发布之后）

被缓存的重算对象：`hyperreal::Rational` 的精确朝向谓词，实测 **4 163 ns/次**。

| 形状 | ns/读 | 对重算的加速 |
| --- | ---: | ---: |
| `OnceLock<BigInt>::get` | 0.900 | **4 623×** |
| `OnceLock<u64>::get` | 0.609 | **6 835×** |
| `AtomicU64::load(Acquire)` | 0.600 | **6 943×** |
| `Mutex<hyperreal::Rational>` lock+read | 15.071 | 276× |

首次初始化（含真实计算）实测 6 300 ns 一次——与「之后每次 0.6 ns」相比，
**第 11 次读取就已经回本**。

## 3. 多线程：只读发布值不串行，`Mutex` 串行

同一发布值，N 个线程各读固定次数，报告**每线程每次**的耗时：

| 线程数 | `AtomicU64` ns/次 | `Mutex` ns/次 |
| ---: | ---: | ---: |
| 1 | 0.847 | 18.7 |
| 4 | 1.056 | 356.4 |
| 8 | 1.405 | 651.8 |

- `AtomicU64` 从 0.85 涨到 1.41 ns——**内存带宽的自然劣化，不是锁竞争**。
- `Mutex` 从 18.7 涨到 651.8 ns——**35 倍劣化，纯锁竞争**。

即：`Mutex<Real>` 虽然能编译、语义正确，但它把并行读取变回了串行。
对读密集的共享值，这是负优化。

## 4. 三段式模式

```text
recipe（Sync、小）        惰性计算（一次）              发布值（不可变、只读）
─────────────────        ──────────────────           ─────────────────────
&World + 两个 handle  →  OnceLock::get_or_init(..)  →  u64 位模式 / BigInt / 符号
公式输入                →  最贵的那个精确运算        →  同上
```

守门测试 `lazy_exact_value_is_computed_once_and_shared_lock_free` 钉住的性质：

- 八个线程**同时**抢同一个 `OnceLock` 槽，初始化闭包**恰好执行一次**
  （用 `AtomicUsize` 计数断言）。
- 八个线程观察到**同一个**发布值。
- `Mutex<Real>` 路径读数一致（证明两条路语义等价，差别只在吞吐）。

## 5. 本仓库已有的同构实现

`crates/mps-core/src/rapier/shared_arena/` 早就是这个形状：

- `holes.rs`：`(&*(slot.add(8) as *const AtomicU64)).store(pos_x.to_bits(), Ordering::Relaxed)`
  逐字段把 `f64` 位模式写进原子字。
- 写前 `generation += 1 | 1`（变奇数），写后 `generation += 2`（变偶数），
  读方校验前后一致 —— seqlock。
- Java 侧用 `DirectByteBuffer` 直接读同一块内存（跨语言共享）。
  布局见 [cosmos-arena.md](../cosmos-arena.md)。

所以 ADR-0045 不是引入新范式，是**把仓库里已经正确的范式推广到精度层**。

## 6. 不适用清单

| 场景 | 为什么不行 |
| --- | --- |
| 每步都变的刚体位姿/速度 | 每步失效，缓存是纯开销 |
| 精确算术做累积 | 位宽每步 ×3，见 [composition-strategy.md](composition-strategy.md) §4 |
| 无失效判据的按句柄缓存 | `packed u64` 句柄删除后复用代，旧值会冒充新值 |
| 用缓存「修复」错误的谓词 | 错的谓词缓存一万次仍是一万个错值；精度问题归 ADR-0044 |

## 7. 复评触发条件

1. `hyperreal::Real` 若变成 `Sync`（缓存改线程安全容器），第 1 节的
   `OnceLock<Real>` / `RwLock<Real>` 两条约束失效，可以直接共享活对象。
   这同时是 [ADR-0042](../adr/0042-hyperreal-availability-boundary.md) 判据 1 的复评条件。
2. `Mutex` 在多线程下的劣化若消失（例如换成无竞争的自适应锁），
   「必须降级成不可变值」这条可以放松——但这不会改变读成本量级差异（0.6 vs 15 ns）。
