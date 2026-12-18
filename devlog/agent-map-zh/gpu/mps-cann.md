# mps-cann — 昇腾 NPU 后端

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-cann.md](../../agent-map/gpu/mps-cann.md) · **同类** [mps-gpu](mps-gpu.md)、[mps-emu64](mps-emu64.md)、[mps-gpu-abi](mps-gpu-abi.md)

**负责** 华为昇腾通路：运行期装载 CANN / AscendCL，用三个 f32 肢模拟一个 f64。3.5k 行，外加 `kernels/` 下的 Ascend C kernel。它在分发器的默认顺序里排第一。

**入口** [lib.rs](../../../crates/mps-cann/src/lib.rs) · **kernel** `kernels/`（`fluid.c`、`soft.c`、`tf64.h`）。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 三肢类型及其算术 | `kernels/tf64.h`，转写自 [mps-emu64](mps-emu64.md) |
| 驱动装载、流、缓冲 | [lib.rs](../../../crates/mps-cann/src/lib.rs) |
| 工具链探测 | `build.rs`（找不到时置 `no_cann_toolkit`） |

## 不能破坏

- **kernel 算术必须与 `mps-emu64` 参考实现逐位相同**。在没有昇腾硬件的机器上，那份参考实现是唯一的证明。
- **没有 CANN 工具链也必须能编译、能装载**：此时库返回 `STATUS_BACKEND_UNAVAILABLE`，而不是加载失败。
- 大于等于 `f32::MAX` 的输入一律以 `STATUS_INVALID_ARGUMENT` 拒绝，绝不截断。
- 依然没有 f32 路径：f64 是被拆成三肢，不是被降级。

## 怎么验证

`crates/mps-test/src/gpu/` —— `emu64.rs`（参考算术对真实 `f64`）以及契约 / 装载测试。这里的验收是编译期与契约级的：开发环境没有昇腾设备，仓库也是这么写的，不假装跑过。

## 怎么改

1. 先改 [mps-emu64](mps-emu64.md) 里的参考算术，再转写进 `tf64.h`。
2. 改 kernel 之前，先用向量把两边互相校对。
3. 阶段接口必须与 [mps-gpu-abi](mps-gpu-abi.md) 一致。
