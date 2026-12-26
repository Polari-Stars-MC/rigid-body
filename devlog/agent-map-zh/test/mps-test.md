# mps-test — 测试镜像与守卫

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-test.md](../../agent-map/test/mps-test.md) · **相邻** 所有 crate 的测试都在这里

**负责** 全仓库的测试：一个 crate 一个目录，一个目录一个 Cargo feature，`default` 全开。124k 行、255 个文件、2848 条生成的测试项。源 crate 里不允许出现 `#[cfg(test)]`。

**入口** [lib.rs](../../../crates/mps-test/src/lib.rs) —— 每个 crate 一棵 `pub mod` 树。

## 每个 crate 的镜像在哪

| 目录 | feature | 镜像对象 |
| --- | --- | --- |
| `formula/` | 始终编译 | `mps-formula/src` |
| `molecular/` | `molecular` | `mps-molecular/src` |
| `rapier/` | `core` | `mps-core/src/rapier` |
| `cosmos/` | `cosmos` | `mps-cosmos/src`（去掉 `lib.rs`、`ffi.rs`） |
| `arena/` | `arena` | `mps-arena/src` |
| `mode_abi/` | `mode_abi` | `mps-mode-abi/src` |
| `unsafe_/` | `unsafe_` | `mps-unsafe/src` |
| `ffm/` | `ffm` | `mps-ffm/src` |
| `jni/` | `jni` | `mps-jni/src` + Java fixture |
| `gpu/` | `gpu` | 分发器与契约 |
| `web/` | `web` | 站点的语言文件 |
| `guards/` | `guards` | 全仓库扫描 |

规则（[verify_module_mirror.rs](../../../crates/mps-test/src/guards/verify_module_mirror.rs)）是**按目录列表**算出来的：

```text
formula/ == files(mps-formula/src) - 与 mps-core/src/rapier 同名的那些
rapier/  == files(mps-core/src/rapier) + 已登记的测试专用额外文件
arena/   == files(mps-arena/src)   - lib.rs
unsafe_/ == files(mps-unsafe/src)  - lib.rs
cosmos/  == files(mps-cosmos/src)  - lib.rs, ffi.rs
gpu/     == 分发器的每个模块都有一个引用它的镜像文件
```

所以：新公式模块如果名字被 `rapier/mod.rs` 重新导出，镜像要放 `rapier/` 而不是 `formula/`。新模块需要镜像文件**和**对应树里的 `pub mod` 一行，两个都不能少。

## 七个守卫

| 守卫 | 钉住什么 |
| --- | --- |
| [verify_module_mirror.rs](../../../crates/mps-test/src/guards/verify_module_mirror.rs) | 每个源模块都有镜像，且"文件 / 目录"形态一致 |
| [no_inline_cfg_test.rs](../../../crates/mps-test/src/guards/no_inline_cfg_test.rs) | 源 crate 里没有 `#[cfg(test)]` |
| [verify_ffi_guard.rs](../../../crates/mps-test/src/guards/verify_ffi_guard.rs) | 每个 FFI 入口都有 panic 屏障 |
| [verify_metrics_sync.rs](../../../crates/mps-test/src/guards/verify_metrics_sync.rs) | `metrics.rs` 与重新扫描的结果一致 |
| [readme_metrics.rs](../../../crates/mps-test/src/guards/readme_metrics.rs) | 两份 README 的规模表都来自 `metrics.rs` |
| [docs_index_consistency.rs](../../../crates/mps-test/src/guards/docs_index_consistency.rs) | `devlog/` 每页都能从 [main.md](../../main.md) 到达；相对链接可解析；文档点名的文件存在；正文字数指标与 `metrics.rs` 一致 |
| [comment_language.rs](../../../crates/mps-test/src/guards/comment_language.rs) | `crates/` 下没有中文散文注释（字符串数据允许；Java fixture 只降不升） |

## 这个 crate 里还有

- [build.rs](../../../crates/mps-test/build.rs) 把生成头文件里的每条声明变成 `extern "C"` 引用，于是"符号被裁掉"会在**链接期**失败，而不是等宿主加载时才发现。只在该 feature 下存在的名字列在 `FEATURE_GATED`，这张表本身也对着头文件校验。
- [tests/handle_release.rs](../../../crates/mps-test/tests/handle_release.rs) 是独立二进制，用计数分配器证明销毁 cosmos 句柄时真实对象被释放。

## 怎么验证

只改文档 / 镜像 / 注释语言 / 指标时：

```powershell
cargo test -p mps-test --no-default-features --features guards
```

只测一个 crate：`cargo test -p mps-test --no-default-features --features cosmos`（feature 会带上它的全部上游）。

## 怎么改

1. 新源模块 → 同名镜像文件 + [lib.rs](../../../crates/mps-test/src/lib.rs) 里对应树的 `pub mod`。
2. 新行为 → 写断言数字或不变量的测试，不要只断言"入口返回成功"。
3. 测试数变了 → `cargo run -p xtask -- dump-metrics` 和 `... -- readme-metrics`，见 [gate](../contracts/gate.md)。
4. 一个目录一个 feature：不要把测试塞进那个 crate 的 CI 作业没开启的目录。
