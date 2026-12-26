# mps-formula — pure equations

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-core](../core/mps-core.md), [mps-cosmos](../cosmos/mps-cosmos.md)

**Owns** every pure computation: classical mechanics, continuum, chemistry, optics, quantum, astrophysics,
thermodynamics, spaceflight, rotorcraft, and one file per scientist. 42k lines, 166 files, 163 C
exports, 1132 public functions, 147 formula sub-modules.

**Entry** [lib.rs](../../../crates/mps-formula/src/lib.rs) — an alphabetical `pub mod` list; that list
is the table of contents. **Depends on** `mps-bindgen-macro` only. **Never** rapier, handles or an arena.

## Where things are

| topic | path |
| --- | --- |
| what exists at all | [lib.rs](../../../crates/mps-formula/src/lib.rs) |
| physics / engineering equations | the top-level `*.rs` files (`acoustics`, `astrophysics`, `math`, `thermodynamics`, `quantum`, `plasma`, …) |
| curated constants, celestial bodies, moons | [celestial_data.rs](../../../crates/mps-formula/src/celestial_data.rs), `constants.rs` |
| ephemerides | [ephemeris.rs](../../../crates/mps-formula/src/ephemeris.rs), `ephemeris_bodies.rs` |
| one file per scientist, grouped by discipline | [scientists/mod.rs](../../../crates/mps-formula/src/scientists/mod.rs), `disciplines/` |
| orbital / launch / comms / thermal equations | [spaceflight/mod.rs](../../../crates/mps-formula/src/spaceflight/mod.rs) |
| rotorcraft equations | [rotor/mod.rs](../../../crates/mps-formula/src/rotor/mod.rs) |
| the C surface and its value types | [ffi/mod.rs](../../../crates/mps-formula/src/ffi/mod.rs), `ffi/types/` |

## Don't break

- **Domain policy** ([domain.rs](../../../crates/mps-formula/src/domain.rs)): inputs must be finite,
  results must be finite, and a failure is `Option` / `Result` with `FormulaError`. Validation never
  reads or writes the FFI error slot — only the `ffi` boundary reports codes.
- **No rapier type, no handle, no arena** in a signature. This crate is what lets `mps-core` and
  `mps-cosmos` stay independent of each other.
- A new module needs its `pub mod` in the alphabetical block **and** a mirror file; the union rule on
  [mps-test](../test/mps-test.md) decides whether it is mirrored under `formula/` or `rapier/`.

## Prove it

`crates/mps-test/src/formula/` — plus the `rapier/` mirror files for the ~25 names that `mps-core`
re-exports.

## Change it

1. Add the module under `crates/mps-formula/src/`, `pub mod` it in [lib.rs](../../../crates/mps-formula/src/lib.rs).
2. Write the `//!` header first: what it computes, the units, and what it refuses.
3. Expose it through `ffi/` only if a host needs it; add value types to `ffi/types/`.
4. Add the mirror test; run `cargo run -p xtask -- dump-metrics` and `... -- readme-metrics` if the
   function count moved.
5. `cargo test -p mps-test --no-default-features --features guards formula`.
