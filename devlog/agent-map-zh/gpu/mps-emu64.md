# mps-emu64 — 用三个 f32 肢表达 f64

**索引** [agent-map-zh.md](../../agent-map-zh.md) · **English** [mps-emu64.md](../../agent-map/gpu/mps-emu64.md) · **同类** [mps-cann](mps-cann.md)、[mps-gpu-abi](mps-gpu-abi.md)

**负责** 昇腾 kernel 转写所依据的参考算术：把 `f64` 拆成三个 `f32` 肢再合并，以及这套表示上的无误差加、乘、除、开方。约 72 位有效位，所以一致性容差保持 `1e-12`。0.5k 行，`#![no_std]`、不分配、无 `unsafe`、**零依赖**。

**入口** [lib.rs](../../../crates/mps-emu64/src/lib.rs)。

## 文件在哪

| 主题 | 路径 |
| --- | --- |
| 拆分 / 合并 | [lib.rs](../../../crates/mps-emu64/src/lib.rs) |
| 加、乘、除、开方 | 同文件 |
| 转写目标 | `crates/mps-cann/kernels/tf64.h` |

## 不能破坏

- **不许加依赖、不许分配、不许 `unsafe`**。存在的意义就是 kernel 能照抄一份而不拖进运行时。
- 相对误差本身是承诺的一部分：镜像是拿精确有理数当 oracle 测出来的（最坏约 `2.5e-22`）。悄悄放松它就等于改了后端的精度故事。
- 拆分/合并在文档声明的 `f64` 范围内必须精确。

## 怎么验证

`crates/mps-test/src/gpu/emu64.rs` —— 拆肢、四个运算，以及和真实 `f64`（误差界再对精确有理数）的比较。

## 怎么改

1. 先改 Rust 参考实现，跑镜像，读出实测误差。
2. 之后才转写进 [mps-cann](mps-cann.md) 的 `kernels/tf64.h`。
3. 误差界变了，就要在后端容差被记录的地方写明。
