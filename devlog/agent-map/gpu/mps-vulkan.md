# mps-vulkan — the f64 Vulkan backend

**Index** [agent-map.md](../../agent-map.md) · **category** [gpu](mps-gpu.md) · **neighbours** [mps-gpu](mps-gpu.md), [mps-gpu-abi](mps-gpu-abi.md)

**Owns** the one device backend: Vulkan through `ash`, compute kernels as WGSL string literals
compiled to SPIR-V in process by `naga`, all arithmetic in f64. 2.6k lines, `cdylib` only.

**Entry** [lib.rs](../../../crates/mps-vulkan/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| instance / device selection, queues | [device.rs](../../../crates/mps-vulkan/src/device.rs) |
| the kernels (WGSL literals) and pipelines | [kernels.rs](../../../crates/mps-vulkan/src/kernels.rs) |
| the fluid three-pass pipeline | [fluid.rs](../../../crates/mps-vulkan/src/fluid.rs) |
| the soft-body strain limiter | [soft.rs](../../../crates/mps-vulkan/src/soft.rs) |

## Don't break

- **No f32 path, not even as a fallback.** The device must expose `shaderFloat64` or the backend
  refuses with a status code.
- **The shaders stay Rust string literals.** The tree intentionally carries no `.wgsl` / `.glsl` /
  `.spv` file and needs no shader toolchain.
- The backend keeps no process-wide device cache ([mps-gpu](mps-gpu.md) explains why).
- Parity with the CPU reference is `1e-12`; a kernel change that loosens it is a behaviour change.

## Prove it

`crates/mps-test/src/gpu/` — the contract tests plus the device/CPU parity run (skipped without a
device). On the development machine the parity run is the real acceptance evidence.

## Change it

1. Edit the WGSL literal and the pipeline that consumes it together.
2. Keep the stage interface identical to [mps-gpu-abi](mps-gpu-abi.md); never add an f32 parameter.
3. Run the parity test on a machine with `shaderFloat64`; a compile-only pass is not evidence.
