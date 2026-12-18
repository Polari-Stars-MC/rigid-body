# mps-build-common — the shared cbindgen call

**Index** [agent-map.md](../../agent-map.md) · **category** tooling · **neighbours** [xtask](xtask.md), [mps-core](../core/mps-core.md)

**Owns** one function, `run_cbindgen`, shared by the three `build.rs` scripts that generate published
headers ([rigid_body.h](../../../crates/mps-core/include/rigid_body.h),
[cosmos.h](../../../crates/mps-cosmos/include/cosmos.h),
[mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h)). 0.2k lines.

**Entry** [lib.rs](../../../crates/mps-build-common/src/lib.rs).

## Don't break

- The headers are **build outputs**: a change here can make all three regenerate differently at once.
  Run the `headers` step instead of trusting a diff you did not produce.
- Each crate still owns its own `cbindgen.toml` (export list, renames, exclusions); this crate only
  invokes the tool the same way.

## Prove it

`xtask verify` steps `headers`, `headers-cc`, `abi-audit` — see [gate](../contracts/gate.md).

## Change it

1. Change the call only for a reason that applies to all three headers.
2. Rebuild all three crates, inspect the header diffs, and run the gate.
