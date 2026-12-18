# mps-gpu — 分发器

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-gpu.md](../../agent-map/gpu/mps-gpu.md) · **同类** [mps-gpu-abi](mps-gpu-abi.md)、[mps-vulkan](mps-vulkan.md)、[mps-cann](mps-cann.md)、[mps-emu64](mps-emu64.md)

**负责** 宿主唯一打开的那个库：找到一个可用后端，把 f64 契约转发过去。0.8k 行，只有 `cdylib`——宿主按名字解析 `mps_gpu_*_v1`，从不链接它。

**入口** [lib.rs](../../../crates/mps-gpu/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 后端选择、原因码 | [backend.rs](../../../crates/mps-gpu/src/backend.rs)、[lib.rs](../../../crates/mps-gpu/src/lib.rs) |
| 它转发的契约 | [mps-gpu-abi](mps-gpu-abi.md) |

## 不能破坏

- **`MPS_GPU_BACKEND` 只排序，不限制。** 把它写成过滤器，宿主就会惊讶地发现某个"没选"的后端照样跑了。
- **不做进程级设备缓存。** 丢过设备就不能再交出去；共享缓存会把这个 bug 原样带回来。
- 后端缺失或损坏时要返回状态码，不能 panic，也不能在没有原因码的情况下静默跳过。
- 默认顺序里 `mps-cann` 在 `mps-vulkan` 之前，所以昇腾机器默认用 NPU。

## 怎么验证

`crates/mps-test/src/gpu/` —— "没有库"的路径、假后端、原因码映射，以及有设备时的双端一致性运行。

## 怎么改

1. 新后端 → 加进候选列表和原因码映射；契约在 [mps-gpu-abi](mps-gpu-abi.md)。
2. 分发器里不许出现图形依赖：它只能打开一个库。
3. 有设备、无设备两种情况下都重跑 `mps-test/src/gpu/`。
