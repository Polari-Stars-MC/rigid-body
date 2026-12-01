# 边界

越过这些线的改动要先有 ADR，或者先改对应的守门测试并在同一变更里说明。章节号的权威索引仍是仓库根 [DESIGN.md](../DESIGN.md) 与 [OPTIMIZATION.md](../OPTIMIZATION.md)。

> **分区读取**：依赖 L5-32 · 错误两条通道 L33-57 · ABI 兼容 L58-71 · 句柄与内存 L72-79 · Feature L80-91 · 测试边界 L92-100 · 生成物 L101-114 · 数值 L115-121 · 文档边界 L122+


## 依赖方向

允许：

```text
mps-bindgen-macro ← mps-formula ← mps-core    ← mps-jni
                                ← mps-cosmos  ← mps-jni
                                ← mps-web
mps-core ← mps-ffm ← mps-jni
mps-build-common ← mps-core/build.rs、mps-cosmos/build.rs
rapier3d-f64 ← 只有 mps-core 与 mps-cosmos
```

禁止：

- `mps-formula` 依赖 `rapier3d`、`mps-core`、`mps-cosmos`，或在签名里出现 `WorldHandle`。
- `mps-cosmos` 依赖 `mps-core`，或调用它的 C ABI / 共享 arena / 力律表。
- `mps-web` 依赖 `mps-core` 或 `mps-cosmos`。文档站不链接模拟器。
- 把 `rapier/` 加进根 workspace members。
- 为了通过编译而给公式 crate 加物理世界类型。
- 把 `hyperreal` 或任何大整数/精确算术标量放进 `mps-formula`、`mps-core`、
  `mps-cosmos`、`mps-jni`。它们只允许是 `mps-test` 的 dev-dependency。
  四条判据（`Real` 非 `Sync`、ABI 是 `double` 位模式、精确表示随步数增长、LGPL 分发义务）
  见 [ADR-0042](adr/0042-hyperreal-availability-boundary.md) 与
  [ADR-0043](adr/0043-exact-arithmetic-alternatives.md)。

`mps-test` 可以同时依赖公式、core、cosmos、ffm 和 rapier，因为它是检测层，不是库。

## 错误有两条通道，不许混用

| 通道 | 谁用 | 失败长什么样 |
| --- | --- | --- |
| `FormulaError` | 纯公式的 `_checked` API | `Result`。不读不写线程局部槽 |
| `ERR_*` + `last_error_*` | C ABI / JNI | 返回哨兵，细节在调用线程的槽里 |

七个码两边都是字面常量，数值必须相同：

| 码 | 值 |
| --- | --- |
| `ERR_OK` | 0 |
| `ERR_NULL_POINTER` | 1 |
| `ERR_INVALID_ARGUMENT` | 2 |
| `ERR_NOT_FOUND` | 3 |
| `ERR_CAPACITY` | 4 |
| `ERR_UNSUPPORTED` | 5 |
| `ERR_INTERNAL` | 6 |

定义位置：`crates/mps-formula/src/error.rs` 与 `crates/mps-core/src/rapier/error.rs`。core 侧用 `const _: () = { assert!(...); }` 钉住。守门：`error_consistency`。

数值域错误在 FFI 上变成 `ERR_INVALID_ARGUMENT`，不是 `ERR_INTERNAL`。`ERR_INTERNAL` 留给 `ffi_guard` 接住的 panic。指针问题保持 `ERR_NULL_POINTER`。

`last_error_message` 返回的指针属于 Rust 的线程局部槽，下一次同线程报错就失效，调用者不得 free。槽不跨线程。

## ABI 兼容

已发布的 `extern "C"` 名字、参数顺序、`#[repr(C)]` 布局、失败哨兵、`_flag` 变体，默认冻结。

可以加新符号。不可以：

- 改已有符号的签名或改名后只留新名字。
- 把 Rapier / Rust 枚举、引用、`Vec`、`String` 放进 ABI。
- 让 `extern "C"` 函数在 panic 时展开进宿主。每个入口走 `ffi_guard`；根 `profile.release` 保持 `panic = "unwind"`。
- 手改 `rigid_body.h` / `cosmos.h`。改 Rust 侧可导出项，然后重新构建，提交生成结果。
- 改 `shared_arena` 已发布常量而不升版本。两侧常量（Rust 侧都叫 `ARENA_VERSION`，导出到 C 头文件时是 `MPS_ARENA_VERSION` 与 `COSMOS_ARENA_VERSION`，刻意不同名以免同时 `#include` 时宏重定义）与 `mps-ffm::ABI_VERSION` 一起动。守门：`arena_compat`、`version_consistency`。

`mps-ffm` 当前只承诺三件事：版本号，以及「这份库带 FFM / JNI 探针」。它不是第二套物理 API。

## 句柄与内存

- 世界和 builder 的指针由创建它的那一侧 destroy。不在 Java 里 `free`。
- packed `u64` 在删除并复用代后失效。不要把句柄当数组下标缓存到对象死亡之后。
- 共享 arena 与 force queue 是给 DirectByteBuffer 的零拷贝布局。改字段偏移等于改 ABI。
- 默认碰撞体策略只影响之后的 `worldInsertDefaultCollider`。它不关闭全局碰撞，也不替换已经插入的形状。见 [world-collision-mode.md](world-collision-mode.md)。
- 刚体中心 BVH 只服务区域策略查询。它不替代 Rapier 的碰撞体 BVH，也不允许外部换掉 `bodies` 集再指望索引仍对。见 [body-spatial-index.md](body-spatial-index.md)。

## Feature

`default = []`。CI 只编默认集。

| Feature | 开了什么 | 约束 |
| --- | --- | --- |
| `anvilkit-bridge` | `anvilkit` + `bevy_ecs`，模块整段 `cfg` | 不得进入 `default`。`--all-features` 会编到有既存错误的测试，不要顺手开 |
| `relative-force` | 相对力路径 | 同上，默认关 |
| `profiler` | `rapier3d/profiler` | 只用于步进矩阵的分阶段列。验收绝对时间时不要开 |

大型可选集成用 `cfg(feature)` 把门关死，而不是运行时探测后半初始化。

## 测试边界

- 集成测试只放 `mps-test`，目录与源模块镜像。守门：`verify_module_mirror`。
- 源 crate 不放 `#[cfg(test)]` 模块来代替镜像。守门：`no_inline_cfg_test`。
  - 被测项不是 `pub` 时，把它改成 `pub` 并注明「仅为 `mps-test` 可测」，不要就地写内联测试。`registry.rs` 与 `cross_validate.rs` 是范例：只在 crate 内可见的项不进 C 头文件，改成 `pub` 不动 ABI 面。
  - 唯一豁免是 `mps-web`（文档站的 i18n 守卫要读自身 locale 目录，而文档站不依赖 `mps-test`）。理由写在该测试的 `ALLOWED` 表里，不是散落的 `#[allow]`。
- 守门测试失败时修产生漂移的那一侧，不要 `#[ignore]`、不要放宽断言来让 CI 绿。
- 性能矩阵是 `#[ignore]`，不进默认 `cargo test`。跑法见 [world-step-benchmarks.md](world-step-benchmarks.md)。

## 生成物

| 文件 | 生成命令 | 可否手改 |
| --- | --- | --- |
| `crates/mps-core/include/rigid_body.h` | 构建 `mps-core`（cbindgen） | 否。`xtask verify` 的 `headers` 步 + Linux CI 会 diff |
| `crates/mps-cosmos/include/cosmos.h` | 构建 `mps-cosmos`（cbindgen） | 否。同上 |
| `crates/mps-web/src/metrics.rs` | `cargo run -p xtask -- dump-metrics` | 否。仓内守门 `verify_metrics_sync`（3 个核心计数）+ `xtask verify` 的 `metrics` 步（全部 18 个常量） |
| `docs/CAPABILITY_MAP.md` | `cargo run -p xtask -- capability-map` | 否。`xtask verify` 的 `capability-map` 步用 `--check` 比对 |
| xtask `gen-java` 输出 | `cargo run -p xtask -- gen-java [dir]` | 否 |

**Java 业务源码在仓库外，但 Java 契约测试在本仓库内。** `crates/mps-test/java/` 有 6 个 fixture 目录（`collision-mode` / `cosmos-floating-origin` / `debug-recording` / `baker-cache` / `recording-events` / `replay-viewer`），CI 的 `jni-smoke` job 用真实 JVM 编译并运行前五个。前五个 fixture 的类都叫 `org.polaris2023.mps.MPSNative`——这正是 `mps-jni` 导出前缀 `Java_org_polaris2023_mps_MPSNative_*` 要求的类名，所以它们必须**各编到独立目录**，否则同名类会互相覆盖。改了 JNI 方法名、参数或返回语义，必须同步 fixture——`xtask verify` **不覆盖**这一层，Rust 测试全绿也不代表 CI 会绿。JNI 符号是契约，Java 声明要跟 C 头文件走，而不是反过来改 Rust 去凑一份未提交的 Java。

其中四个 fixture（`cosmos-floating-origin` / `debug-recording` / `baker-cache` / `recording-events`）用 `java.lang.foreign` 做 out 缓冲。该 API 在 JDK 21 是 **preview**，`javac` 不加 `--enable-preview` 直接报 `MemorySegment is a preview API and is disabled by default`，且 preview 类文件运行时也要同一开关；JDK 22（JEP 454）起定稿。CI 因此 pin **JDK 22**。写这两个 fixture 时注意：`MemorySegment` 只有 `get/set(ValueLayout, long, …)`，**没有** `getDouble(long)` / `setDouble(long,double)` 这类按索引的便捷方法（JDK 21–25 都没有，别照别的语言直觉写）。

## 数值

- 模拟与公式的浮点是 f64。不要在 ABI 上另开一套 f32 世界。
- 纯公式：NaN 与无穷大是非法输入，除非该函数的文档点名允许某一个无穷结果。没有全局 `allow_infinity` 开关。
- 次正规数和向 0 下溢按 IEEE 754。下溢成 0 的分母仍然是除零。
- 保守的有限性检查可以拒绝「数学上有限、但中间值溢出」的极端输入。这是策略，不是 bug。细节在 [formula-numeric-domains.md](formula-numeric-domains.md)。

## 文档边界

- 根 `README.md` 只保留人能在一屏内看完的介绍。
- `AGENTS.md` 只保留代理操作约定，不复制源文件导览。
- `DESIGN.md` / `OPTIMIZATION.md` 只保留被代码引用的章节。不要给它们编新的叙事章节号。
- 新的不可逆决定写 [adr/](adr/README.md)，新的「已被钉住」的行为写 [evidence/](evidence/README.md)，并指向真实测试或命令。
- 新文档必须进索引：`docs/README.md`（专题/集成）、[adr/README.md](adr/README.md)、[evidence/README.md](evidence/README.md) 或 [mps-core.md](mps-core.md) 之一。守门：`docs_index_consistency`。
