# mps-emu64 — f64 on three f32 limbs

**Index** [agent-map.md](../../agent-map.md) · **category** [gpu](mps-gpu.md) · **neighbours** [mps-cann](mps-cann.md), [mps-gpu-abi](mps-gpu-abi.md)

**Owns** the reference arithmetic the Ascend kernels transliterate: split `f64` into three `f32`
limbs and combine them back, plus the error-free add / mul / div / sqrt on that representation. About
72 significant bits, so the parity tolerance stays `1e-12`. 0.5k lines, `#![no_std]`, allocation-free,
`unsafe`-free, **zero dependencies**.

**Entry** [lib.rs](../../../crates/mps-emu64/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| split / combine | [lib.rs](../../../crates/mps-emu64/src/lib.rs) |
| add, mul, div, sqrt | same file |
| the transliteration target | `crates/mps-cann/kernels/tf64.h` |

## Don't break

- **No dependency, no allocation, no `unsafe`.** The whole point is that a kernel can include an
  equivalent without dragging a runtime along.
- The relative error is part of the claim: the mirror measures it against an exact rational oracle
  (worst case ~`2.5e-22`). Loosening it silently changes the backend's accuracy story.
- Split/combine must be exact over the documented `f64` range.

## Prove it

`crates/mps-test/src/gpu/emu64.rs` — the limb split, the four operations, and the comparison against
real `f64` (and against exact rationals for the error bound).

## Change it

1. Change the Rust reference, run the mirror, read the measured error.
2. Only then transliterate into `kernels/tf64.h` in [mps-cann](mps-cann.md).
3. If the error bound moved, say so where the backend's tolerance is documented.
