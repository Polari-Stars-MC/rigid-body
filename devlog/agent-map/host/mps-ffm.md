# mps-ffm — the ABI probe

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-jni](mps-jni.md), [mps-core](../core/mps-core.md)

**Owns** the small cdylib a JVM loads first to confirm the surface before doing work: `abi_version`,
`abi_supports_ffm`, `abi_supports_jni`, and the formula-layer error channel (`last_error_*`,
`error_code_name`) for hosts that call `mps-formula` entries directly. 0.3k lines.

**Entry** [lib.rs](../../../crates/mps-ffm/src/lib.rs).

## Where things are

| topic | path |
| --- | --- |
| the probe entries and the version history | [lib.rs](../../../crates/mps-ffm/src/lib.rs) |
| what the version protects | [cross-crate](../contracts/cross-crate.md) |
| the arena feature negotiation | [mps-core](../core/mps-core.md) |

## Don't break

- **`ABI_VERSION` is 5** and covers the whole surface, not one crate. Bumping it is a deliberate act:
  the version history in `lib.rs` records which change forced which bump (the domain level, the
  command protocol, the slot strides).
- **The error slot is thread-local and per cdylib instance.** A JVM that loads both `libmps` and this
  probe has two slots; read `last_error_*` from the library that produced the error.
- It must ask for the arena **explicitly** (`default-features = false` plus its own feature), or a
  stripped host gets the arena back through feature unification.

## Prove it

`crates/mps-test/src/ffm/` — the probe contract, version consistency, and the arena-compatibility
probe.

## Change it

1. Additive symbol → still a version decision: record it in the history table.
2. Breaking change → bump `ABI_VERSION`, update the history, and note it in the change record.
3. Re-run `mps-test/src/ffm/` and the gate.
