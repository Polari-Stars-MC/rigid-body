# mps-gpu-abi — the loadable GPU contract

**Index** [agent-map.md](../../agent-map.md) · **category** [gpu](mps-gpu.md) · **neighbours** [mps-gpu](mps-gpu.md), [mps-vulkan](mps-vulkan.md), [mps-cann](mps-cann.md)

**Owns** the C contract between the host and the loadable backends: symbol names, versioned stage
structs, kernel parameter blocks, status codes. **Contract v2, f64 only.** 0.5k lines, no device
code, no `#[no_mangle]` symbol of its own.

**Entry** [lib.rs](../../../crates/mps-gpu-abi/src/lib.rs). **Depends on** `bytemuck` only.

## Where things are

| topic | path |
| --- | --- |
| stage structs, symbol names, status codes | [lib.rs](../../../crates/mps-gpu-abi/src/lib.rs) |
| the panic barrier helpers (`guard_status`, `guard_len`) | same file — every backend entry uses one |
| who links it | [mps-core](../core/mps-core.md), [mps-gpu](mps-gpu.md), [mps-vulkan](mps-vulkan.md), [mps-cann](mps-cann.md) |

## Don't break

- **The contract version is separate from `ABI_VERSION`.** v2 means f64 stage structs and `_v2` step
  symbols; a backend built against v1 must be refused, not reinterpreted.
- **No f32 anywhere.** The f32 policy fields are reserved, the rigid stage is gone.
- Keep it type-only and dependency-light: the host and every backend link it statically.

## Prove it

`crates/mps-test/src/gpu/` — `abi_contract.rs` pins the numbers, `loader_contract.rs` the symbol and
status surface, `device_parity.rs` the numbers a real device must reproduce.

## Change it

1. Additive with a version bump; never widen a struct in place.
2. Update the host loader ([mps-core](../core/mps-core.md)) and every backend in the same change.
3. `mps-test/src/gpu/` proves the three sides agree; the `verify_ffi_guard` scan proves the barriers.
