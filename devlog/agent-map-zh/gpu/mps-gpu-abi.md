# mps-gpu-abi — 可装载 GPU 契约

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-gpu-abi.md](../../agent-map/gpu/mps-gpu-abi.md) · **同类** [mps-gpu](mps-gpu.md)、[mps-vulkan](mps-vulkan.md)、[mps-cann](mps-cann.md)、[mps-emu64](mps-emu64.md)

**负责** 宿主与可装载后端之间的 C 契约：符号名、带版本的阶段结构体、kernel 参数块、状态码。**契约 v2，只有 f64。** 0.5k 行，无设备代码，自身不导出 `#[no_mangle]` 符号。

**入口** [lib.rs](../../../crates/mps-gpu-abi/src/lib.rs)。**只依赖** `bytemuck`。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 阶段结构体、符号名、状态码 | [lib.rs](../../../crates/mps-gpu-abi/src/lib.rs) |
| panic 屏障辅助（`guard_status`、`guard_len`） | 同文件——每个后端入口都要用 |
| 谁链接它 | [mps-core](../core/mps-core.md)、[mps-gpu](mps-gpu.md)、[mps-vulkan](mps-vulkan.md)、[mps-cann](mps-cann.md) |

## 不能破坏

- **契约版本与 `ABI_VERSION` 是两回事**。v2 意味着 f64 阶段结构体与 `_v2` 步骤符号；按 v1 构建的后端必须被拒绝，而不是被重新解释。
- **任何地方都没有 f32**。f32 策略字段是保留位，rigid 阶段已删除。
- 保持纯类型、依赖极轻：宿主和每个后端都静态链接它。

## 怎么验证

`crates/mps-test/src/gpu/` —— `abi_contract.rs` 钉数字，`loader_contract.rs` 钉符号与状态面，`device_parity.rs` 钉真实设备必须复现的数值。

## 怎么改

1. 只做增量并升版本；不要原地加宽结构体。
2. 同一次改动里更新宿主加载器（[mps-core](../core/mps-core.md)）和每个后端。
3. `mps-test/src/gpu/` 证明三方一致；`verify_ffi_guard` 证明屏障还在。
