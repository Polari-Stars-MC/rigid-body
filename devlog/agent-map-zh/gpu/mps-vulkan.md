# mps-vulkan — f64 Vulkan 后端

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-vulkan.md](../../agent-map/gpu/mps-vulkan.md) · **同类** [mps-gpu](mps-gpu.md)、[mps-gpu-abi](mps-gpu-abi.md)

**负责** 唯一的设备后端：经 `ash` 直连 Vulkan，kernel 以 WGSL 字符串字面量存在、由 `naga` 在进程内编译成 SPIR-V，全部算术为 f64。2.6k 行，只有 `cdylib`。

**入口** [lib.rs](../../../crates/mps-vulkan/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 实例 / 设备选择、队列 | [device.rs](../../../crates/mps-vulkan/src/device.rs) |
| kernel（WGSL 字面量）与管线 | [kernels.rs](../../../crates/mps-vulkan/src/kernels.rs) |
| 流体三段式管线 | [fluid.rs](../../../crates/mps-vulkan/src/fluid.rs) |
| 软体应变限制器 | [soft.rs](../../../crates/mps-vulkan/src/soft.rs) |

## 不能破坏

- **没有 f32 路径，连兜底都没有。** 设备必须支持 `shaderFloat64`，否则后端直接返回状态码拒绝。
- **着色器留在 Rust 字符串字面量里。** 仓库刻意不带任何 `.wgsl` / `.glsl` / `.spv` 文件，也不需要着色器工具链。
- 不做进程级设备缓存（原因见 [mps-gpu](mps-gpu.md)）。
- 与 CPU 参考实现的一致性容差是 `1e-12`；kernel 改动若放松了它，就是行为变更。

## 怎么验证

`crates/mps-test/src/gpu/` —— 契约测试加上设备/CPU 一致性运行（无设备时跳过）。在开发机上，那次一致性运行才是真正的验收证据。

## 怎么改

1. WGSL 字面量和消费它的管线要一起改。
2. 阶段接口必须与 [mps-gpu-abi](mps-gpu-abi.md) 一致，绝不新增 f32 参数。
3. 在有 `shaderFloat64` 的机器上跑一致性测试；只编译通过不算证据。
