# mps-unsafe — the `sun.misc.Unsafe` accessor

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-arena](mps-arena.md), [mps-mode-abi](mps-mode-abi.md)

**Owns** the metadata surface a JDK 8 / Android host needs to read an arena without
`java.lang.foreign`: published offsets and strides for both flavours, the flags handshake, and two
hand-written Java classes. 3.4k lines, 6 C entries.

**Entry** [lib.rs](../../../crates/mps-unsafe/src/lib.rs) · **header**
[mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) · **tables**
[layout.rs](../../../crates/mps-unsafe/src/layout.rs).

## Where things are

| topic | path |
| --- | --- |
| body-slot tables, flavour ids, change bits | [layout.rs](../../../crates/mps-unsafe/src/layout.rs) |
| the C entries (`mps_unsafe_*`) | `abi.rs` |
| the Java accessors (memory + arena) | [java/org/polaris2023/](../../../crates/mps-unsafe/java) |
| the published numbers | [mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) |

## Don't break

- **Every published offset must match the real writer.** The mirror cross-checks them by writing one
  body through each arena's flush path and reading the bytes back at these offsets.
- **The header must compile as C11 and C++.** That is why `BodySlotLayout` instances, `HEADER_WORDS`
  and the descriptor symbol are `[export] exclude`d in
  [cbindgen.toml](../../../crates/mps-unsafe/cbindgen.toml): cbindgen would render them as C99
  compound literals or as a type it cannot name.
- This crate depends on `mps-arena` only. No physics, no JNI, no arena of its own.

## Prove it

`crates/mps-test/src/unsafe_/` — layout tests plus the two cross-crate checks that pin the tables to
the real publishers.

## Change it

1. Change the layout in [mps-arena](mps-arena.md) or the payload crate first.
2. Update [layout.rs](../../../crates/mps-unsafe/src/layout.rs), then the `[export] include` list in
   the cbindgen file if a new constant becomes public.
3. Update the Java accessors, bump the contract version, and re-run the mirror.
