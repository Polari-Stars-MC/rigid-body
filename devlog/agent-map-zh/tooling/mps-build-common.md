# mps-build-common — 共用的 cbindgen 调用

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-build-common.md](../../agent-map/tooling/mps-build-common.md) · **相邻** [xtask](xtask.md)、[mps-core](../core/mps-core.md)

**负责** 一个函数 `run_cbindgen`，供三个生成头文件的 `build.rs` 共用（[rigid_body.h](../../../crates/mps-core/include/rigid_body.h)、[cosmos.h](../../../crates/mps-cosmos/include/cosmos.h)、[mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h)）。0.2k 行。

**入口** [lib.rs](../../../crates/mps-build-common/src/lib.rs)。

## 不能破坏

- 头文件是**构建产物**：这里改一处，三个头文件可能同时重新生成。要信就信 `headers` 步骤，不要信自己没跑出来的 diff。
- 每个 crate 仍然拥有自己的 `cbindgen.toml`（导出清单、重命名、排除项）；本 crate 只负责用同一种方式调用工具。

## 怎么验证

`xtask verify` 的 `headers`、`headers-cc`、`abi-audit` 三步——见 [gate](../contracts/gate.md)。

## 怎么改

1. 只有"对三个头文件都成立"的理由才改这个调用。
2. 重建三个 crate，逐个看头文件 diff，再跑门禁。
