# mps-gpu — the dispatcher

**Index** [agent-map.md](../../agent-map.md) · **category** [gpu](mps-gpu.md) · **neighbours** [mps-gpu-abi](mps-gpu-abi.md), [mps-vulkan](mps-vulkan.md), [mps-cann](mps-cann.md)

**Owns** the one library the host opens: it finds a working backend and forwards the f64 contract to
it. 0.8k lines, `cdylib` only — the host resolves `mps_gpu_*_v1` by name, it never links this.

**Entry** [lib.rs](../../../crates/mps-gpu/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| backend selection, reason codes | [backend.rs](../../../crates/mps-gpu/src/backend.rs), [lib.rs](../../../crates/mps-gpu/src/lib.rs) |
| the contract it forwards | [mps-gpu-abi](mps-gpu-abi.md) |

## Don't break

- **`MPS_GPU_BACKEND` orders candidates; it never restricts them.** Documenting it as a filter is how
  a host ends up surprised that a backend still ran.
- **No process-wide device cache.** A lost device must never be handed out again; a shared cache
  reintroduces exactly that bug.
- A missing or broken backend answers a status code — it must not panic and must not be silently
  skipped without a reason.
- The default order puts `mps-cann` before `mps-vulkan`, so an Ascend machine uses the NPU.

## Prove it

`crates/mps-test/src/gpu/` — the "no library" path, a fake backend, reason-code mapping, and the
device parity run when a device exists.

## Change it

1. New backend → add it to the candidate list and to the reason mapping; the contract is
   [mps-gpu-abi](mps-gpu-abi.md).
2. Keep the dispatcher free of graphics dependencies: it may only open a library.
3. Re-run `mps-test/src/gpu/` with and without a device.
