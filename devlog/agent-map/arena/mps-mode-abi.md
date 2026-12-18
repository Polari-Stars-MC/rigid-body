# mps-mode-abi — the access-mode contract

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-arena](mps-arena.md), [mps-unsafe](mps-unsafe.md), [mps-jni](../host/mps-jni.md)

**Owns** the handshake between the host library and the optional mode libraries: the descriptor type
a mode library publishes (magic, ABI version, mode id, name, contract version) and the status codes
the host answers with when it refuses one. 1.0k lines, **dependency-free**, no behaviour, and it
exports no symbol of its own.

**Entry** [lib.rs](../../../crates/mps-mode-abi/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| the descriptor type and `check_descriptor` | [lib.rs](../../../crates/mps-mode-abi/src/lib.rs) |
| which symbol each mode publishes | `descriptor_symbol(mode)` in the same file |
| who resolves it at run time | [mps-jni/src/modes.rs](../../../crates/mps-jni/src/modes.rs) |

## Don't break

- **Stay dependency-free and type-only.** The host and both optional libraries link this crate; a
  dependency here is dragged into all three.
- One symbol **per mode** (`mps_arena_mode_descriptor_v1`, `mps_unsafe_mode_descriptor_v1`) is what
  lets both libraries link into one binary. A shared symbol would be a multiple definition, not a
  simplification.
- A stale descriptor must be refusable: bump the contract version instead of widening the struct in
  place.

## Prove it

`crates/mps-test/src/mode_abi/` — the status codes, the name helper, and the descriptors the two
optional libraries actually publish (the half no single crate can test about itself).

## Change it

1. Additive field or new status code → bump `MODE_CONTRACT_VERSION`, keep the old checker honest.
2. Update both descriptors' producers ([mps-arena](mps-arena.md), [mps-unsafe](mps-unsafe.md)) and the
   probe in [mps-jni](../host/mps-jni.md).
3. Re-run `mps-test/src/mode_abi/` and the JNI mode tests.
