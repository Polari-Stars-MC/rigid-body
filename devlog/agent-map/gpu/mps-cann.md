# mps-cann — the Ascend NPU backend

**Index** [agent-map.md](../../agent-map.md) · **category** [gpu](mps-gpu.md) · **neighbours** [mps-gpu](mps-gpu.md), [mps-emu64](mps-emu64.md), [mps-gpu-abi](mps-gpu-abi.md)

**Owns** the Huawei Ascend path: CANN / AscendCL loaded at run time, f64 emulated by three f32 limbs
per value. 3.5k lines plus the Ascend C kernels under `kernels/`. It is first in the dispatcher's
default order.

**Entry** [lib.rs](../../../crates/mps-cann/src/lib.rs) · **kernels** `kernels/` (`fluid.c`, `soft.c`,
`tf64.h`).

## Where things are

| topic | path |
| --- | --- |
| the three-limb type and its arithmetic | `kernels/tf64.h`, transcribed from [mps-emu64](mps-emu64.md) |
| driver load, stream, buffers | [lib.rs](../../../crates/mps-cann/src/lib.rs) |
| toolchain detection | `build.rs` (sets `no_cann_toolkit` when none is found) |

## Don't break

- **The kernel arithmetic must stay bit-for-bit equal to the `mps-emu64` reference.** That reference is
  the only proof available on a machine without Ascend hardware.
- **No CANN toolkit must still build and still load**: the library then answers
  `STATUS_BACKEND_UNAVAILABLE` instead of failing at load.
- Inputs at or above `f32::MAX` are refused with `STATUS_INVALID_ARGUMENT`, never clamped.
- Still no f32 path: the f64 is split, not dropped.

## Prove it

`crates/mps-test/src/gpu/` — `emu64.rs` (the reference arithmetic against real `f64`) and the
contract/loader tests. Acceptance is compile-time and contract-level here; there is no Ascend device
in the development environment, and the repository says so rather than claiming a run.

## Change it

1. Change the reference arithmetic in [mps-emu64](mps-emu64.md) first, then transliterate into
   `tf64.h`.
2. Cross-check both against each other on vectors before touching a kernel.
3. Keep the stage interface identical to [mps-gpu-abi](mps-gpu-abi.md).
