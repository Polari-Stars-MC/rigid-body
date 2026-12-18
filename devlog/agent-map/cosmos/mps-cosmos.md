# mps-cosmos — the space world and the `cosmos_*` C ABI

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-formula](../formula/mps-formula.md), [mps-arena](../arena/mps-arena.md), [mps-core](../core/mps-core.md)

**Owns** the space simulation and every `cosmos_*` entry: 34k lines, 156 C exports,
[cosmos.h](../../../crates/mps-cosmos/include/cosmos.h). **Depends on** formula, arena,
`rapier3d-f64` — **never** `mps-core`.

**Entry** [lib.rs](../../../crates/mps-cosmos/src/lib.rs) — 33 top-level modules plus `frames/`,
`flight/`, `perturbation/`. The C surface is one file,
[ffi.rs](../../../crates/mps-cosmos/src/ffi.rs) (6.9k lines, excluded from the mirror rule — grep it).

## Where things are

| topic | path |
| --- | --- |
| the world and `step` | [world.rs](../../../crates/mps-cosmos/src/world.rs) |
| the eight-level frame graph | [frames/mod.rs](../../../crates/mps-cosmos/src/frames/mod.rs), [level.rs](../../../crates/mps-cosmos/src/frames/level.rs), `frames/graph/` (`create` / `edit` / `query` / `transform` / `validate`) |
| cross-frame conversion and separation | [frames/graph/transform.rs](../../../crates/mps-cosmos/src/frames/graph/transform.rs) |
| `Position` / `Offset` | [offset.rs](../../../crates/mps-cosmos/src/offset.rs) |
| universe domains, galaxy sectors | [domain.rs](../../../crates/mps-cosmos/src/domain.rs), [sector.rs](../../../crates/mps-cosmos/src/sector.rs), `domain_registry.rs` |
| which frame a body belongs to | [frame_scope.rs](../../../crates/mps-cosmos/src/frame_scope.rs) |
| what a body *is* | [body_role.rs](../../../crates/mps-cosmos/src/body_role.rs) |
| gravity, n-body sources | [gravity.rs](../../../crates/mps-cosmos/src/gravity.rs) |
| drag, solar radiation, solar wind, friction | [perturbation/mod.rs](../../../crates/mps-cosmos/src/perturbation/mod.rs) |
| the six orbital integrators | [integrator.rs](../../../crates/mps-cosmos/src/integrator.rs) |
| orbit helpers and diagnostics | [orbit.rs](../../../crates/mps-cosmos/src/orbit.rs), [orbit_diagnostics.rs](../../../crates/mps-cosmos/src/orbit_diagnostics.rs) |
| save / restore | [world_store.rs](../../../crates/mps-cosmos/src/world_store.rs) (v9), [domain_store.rs](../../../crates/mps-cosmos/src/domain_store.rs) (v7), [storage.rs](../../../crates/mps-cosmos/src/storage.rs), [frame_replay.rs](../../../crates/mps-cosmos/src/frame_replay.rs) |
| the cosmos arena payload | [arena.rs](../../../crates/mps-cosmos/src/arena.rs) — the protocol is [mps-arena](../arena/mps-arena.md) |
| radio propagation | [radio.rs](../../../crates/mps-cosmos/src/radio.rs) |
| rotorcraft flight | [flight/mod.rs](../../../crates/mps-cosmos/src/flight/mod.rs) (`dynamics` / `trim` / `stability` / `controller`) |
| spacecraft steps | the small `body_*.rs` files (blast, rcs, reentry, ring, separation, slosh, center) — each one states what it refuses |
| content: belts, galaxies, systems | [belt.rs](../../../crates/mps-cosmos/src/belt.rs), `galaxy.rs`, [solar_system.rs](../../../crates/mps-cosmos/src/solar_system.rs), [star_system.rs](../../../crates/mps-cosmos/src/star_system.rs), `exoplanets.rs` |

Big enough to grep: `ffi.rs` (6,939), `world.rs` (6,688), `world_store.rs` (2,428).

## Don't break

- **In-frame coordinates are authoritative**; `translation` is the cached root view. Force laws consume
  `Offset` only, and separation goes through the nearest common ancestor.
- **Integer lattices first**: sibling sectors subtract in `i128`, sibling domains cancel in `BigInt`
  before an `Offset` is formed. The domain wire form is 96 bytes; an over-wide index is rejected, never
  truncated. `MAX_FRAME_DEPTH == 7`.
- **Framed bodies cannot use `RapierForce`**, and only one level of rotating frame is supported. Both
  are refused rather than approximated.
- **No collider API**: `CosmosWorld` owns a `ColliderSet` only because the pipeline requires one.
  Cross-frame contact is a prepared hook, not a feature.

## Prove it

`crates/mps-test/src/cosmos/` — 51 files; `frames.rs`, `world.rs`, `ffi.rs`, `world_store.rs` and
`integrator.rs` are the big ones. Deliberate refusals and their codes are tabulated in
[cosmos-frame-capabilities.md](../../cosmos-frame-capabilities.md); open limits are in
[POA.md](../../POA.md).

## Change it

1. A model change goes in its own module with a `//!` header stating the error model and the limits.
2. A `cosmos_*` entry goes in [ffi.rs](../../../crates/mps-cosmos/src/ffi.rs): additive only,
   `cosmos_` prefix, whole body in `ffi_guard`, mirror test in `mps-test/src/cosmos/ffi.rs`.
3. An archive change bumps `WORLD_ARCHIVE_VERSION` or `DOMAIN_ARCHIVE_VERSION` and keeps the
   `MIN_VERSION` reader; a rejected archive is the correct answer for an unknown version.
4. Run the crate mirror, then the gate.
