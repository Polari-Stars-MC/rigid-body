# 0045 — 惰性精确值：算一次、发布成不可变、之后只读共享

## 背景

[ADR-0042](0042-hyperreal-availability-boundary.md)~[0044](0044-precision-composition-strategy.md)
把精确算术限制在判定路径，理由是累积路径不可行。但它们回答的是「**用什么类型**」，
没回答另一个轴：**什么时候算、谁来读**。

问题本身很简单：能不能「先不算，需要时算一次，然后多线程共享读值」？
能。但**容器的选择决定成败**，而且 hyperreal 的 `Real` 恰好踩在最坏的那一类上。

实测数据在 [evidence/lazy-shared-values.md](../evidence/lazy-shared-values.md)，
守门测试是 `crates/mps-test/src/precision_ladder.rs` 的
`lazy_exact_value_is_computed_once_and_shared_lock_free`。

## 决定

### 1. 模式：三段式（recipe → 惰性计算 → 不可变发布）

```text
   recipe（Sync、小、可共享）        惰性计算（只发生一次）        发布值（不可变、可共享）
   ─────────────────────           ─────────────────────        ──────────────────────
   &World / 两个 body 的 handle  →  OnceLock::get_or_init(...)  →  u64 位模式 / BigInt
   公式输入参数                    →  最贵的那个精确运算         →  符号 / 位模式 / 精确整数
```

**关键规则：缓存的是「提取出来的不可变值」，不是「活的精确对象」。**

这条规则不是风格问题，是编译期硬约束。`Sync` 的推导链条是：

| 容器 | 能装 `hyperreal::Real` 并保持 `Sync` | 原因 |
| --- | --- | --- |
| `OnceLock<Real>` | ❌ **编译失败** | `Sync` 要求 `T: Sync`，而 `Real: !Sync` |
| `RwLock<Real>` | ❌ **编译失败** | `Sync` 要求 `T: Send + Sync` |
| `Mutex<Real>` | ✅ 可以，但**串行化** | `Sync` 只要求 `T: Send` |
| `OnceLock<BigInt>` / `OnceLock<BigRational>` | ✅ 锁自由读 | 提取出的不可变值本身 `Sync` |
| `OnceLock<u64>` / `AtomicU64` | ✅ 锁自由读 | 纯整数 |

即：`Real` 想跨线程只能进 `Mutex`，而 `Mutex` 一进去就失去并行的意义
（实测 8 线程时每次读 652 ns，比单线程 18.7 ns 慢 35 倍）。
**正确做法是在发布前就把值降级成不可变类型**——符号 (`u64`)、位模式 (`f64` bits)、
或精确整数 (`BigInt`)。

### 2. 本仓库已经在用这个模式

`crates/mps-core/src/rapier/shared_arena/` 就是三段式的工业实现：
`f64` 位模式写进 `AtomicU64`（`Ordering::Relaxed`），外面套一个 seqlock
generation 计数器（写前 +1 变奇数、写后 +1 变偶数，读方校验前后一致）。
Java 侧用 `DirectByteBuffer` 直接读同一块内存。

**所以本条不是引入新范式，是把已有范式显式化，并推广到精度层。**

### 3. 适用边界

| 场景 | 适用 | 理由 |
| --- | --- | --- |
| 同一 body pair 的重复退化判定 | ✅ | 步内不变，跨步才失效 |
| 昂贵超越函数、Mie 级数、CIE 积分 | ✅ | 纯函数，输入相同就同值 |
| 公式层的物理常数 | ✅ | 永不失效 |
| 每步都变的刚体位姿/速度 | ❌ | 每步失效，缓存只是纯开销 |
| 精确算术做累积 | ❌ | 见 ADR-0042 判据 3，位宽爆炸 |

缓存失效的判据必须是**显式的**（句柄代 / 版本号 / 输入 hash），
不能靠「反正算得少」。`packed u64` 句柄删除后复用代
（[BOUNDARY.md](../BOUNDARY.md)「句柄与内存」），所以按句柄缓存必须同时存代数。

### 4. 发布值的选择顺序

按读取成本从低到高，**优先选左边的**：

1. **`AtomicU64` / `OnceLock<u64>`** —— 读 0.6 ns。只够放符号、位模式、`bool` 折叠结果。
2. **`OnceLock<BigInt>`** —— 读 0.9 ns。放精确整数（前提是值真的是整数）。
3. **`Mutex<BigRational>`** —— 读 15 ns 且随线程数劣化。只在必须拿回精确分数时用。

对谓词来说第 1 档就够：调用方要的是**符号**，不是精确分数。

## 后果

- 「先不算、需要时算、多线程共享」这条诉求**成立**，代价是 0.6–0.9 ns/读
  （对 4 163 ns 的重算是 4 600–6 900 倍加速），且只算一次。
- 但**它不解决精度问题，只解决「算得早还是晚」**。一个错的谓词缓存一万次
  仍然是一万个错值。精度问题由 ADR-0044 的 `i128`/`robust` 解决。
- `Mutex<Real>` 是本条明确**不推荐**的形状：正确但串行，8 线程时比单线程慢 35 倍。
  它的唯一合理用途是「持有活 `Real` 的临时互斥」，不是读密集的共享值。
- 缓存必须带失效判据，否则刚体句柄复用会让旧值冒充新值。

## 相关代码

- `crates/mps-core/src/rapier/shared_arena/holes.rs`（`AtomicU64` 位模式 + seqlock generation）
- `crates/mps-core/src/rapier/shared_arena/header.rs`（`Acquire`/`Release` 用法）
- `crates/mps-test/src/precision_ladder.rs`（`lazy_exact_value_is_computed_once_and_shared_lock_free`
  钉「八线程抢同一个槽只算一次」）
- `docs/evidence/lazy-shared-values.md`（全部实测数据与复现）
- `docs/cosmos-arena.md`（同一模式的跨语言版本，Java 侧怎么读）
