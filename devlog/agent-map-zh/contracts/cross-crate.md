# 跨 crate 契约

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [cross-crate.md](../../agent-map/contracts/cross-crate.md) · 只在改动跨出一个 crate 时读。

## 依赖方向

```text
mps-formula   mps-arena   mps-mode-abi          （自身无工作区依赖）
      └───────────┴────────────┬─────────────────┘
                     mps-core │ mps-cosmos
                              │
        mps-jni   mps-ffm   mps-test   mps-web
```

- `mps-cosmos` **绝不**依赖 `mps-core`。
- `mps-formula` 不碰 rapier、handle、仲裁区。
- GPU 栈（[gpu](../gpu/mps-gpu.md)）是可装载的，永远不是交付库的依赖。

## panic

每个 FFI 边界（`extern "C"` 与 `extern "system"`）都有 panic 屏障——`ffi_guard`、`ffi_scalar`，或 GPU / JNI 的等价物。所以工作区根上的 `panic = "unwind"` 是硬约束：一旦 `abort`，Rust panic 在宿主 JVM 里就是进程死亡。

## 错误

- 错误码 `0..=6`：`ERR_OK`、`ERR_NULL_POINTER`、`ERR_INVALID_ARGUMENT`、`ERR_NOT_FOUND`、`ERR_CAPACITY`、`ERR_UNSUPPORTED`、`ERR_INTERNAL`。
- 一个**线程本地**槽，定义在 `mps-formula`，各 crate 再以本地字面量重声明，这样 cbindgen 才能生成 `#define`。
- 槽按 **cdylib 实例**独立：JVM 加载多个我们的库就有多个槽，必须从产生错误的那一侧读 `last_error_*`。
- 拒绝用错误码表达，不给"看起来合理的数字"：`ERR_UNSUPPORTED`，或 cosmos 专用码（如 `COSMOS_FRAME_PRECISION_EXHAUSTED`，见 [cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md)）。

## ABI 稳定性

- `ABI_VERSION` 是 **5**（[mps-ffm](../host/mps-ffm.md)），覆盖整个接口面：层级序号、框架深度、仲裁区步长、命令协议。
- 已发布的符号名与参数不改。扩展只做增量：新符号，或 `_with` 变体。
- 生成头文件是权威（[gate](gate.md)）；C 声明不手工维护。

## feature

- `arena` 在 `mps-core` / `mps-jni` / `mps-ffm` 里默认开启；裁掉后符号仍在，只是回答 `ERR_UNSUPPORTED`。
- `mps-jni`、`mps-test` 对 `mps-core` / `mps-ffm` 使用 `default-features = false` 是**有意的**：新加一条依赖默认值的边，会在裁剪构建的背后把 arena 重新打开（Cargo 会在一次构建中合并 feature）。
- 门控导出要在两处登记（[mps-core](../core/mps-core.md)），由门禁交叉检查。

## 子模块

`rapier/` 是独立 workspace（vendored fork，首次 clone 需要 `git submodule update --init`）。不要在这里"顺手修"它，也绝不要重排它的格式（这正是 `cargo fmt --all` 被禁止的原因）。

## 计数

唯一真源：[metrics.rs](../../../crates/mps-web/src/metrics.rs)，由 `cargo run -p xtask -- dump-metrics` 写入。任何地方都不手抄数字（[gate](gate.md)）。
