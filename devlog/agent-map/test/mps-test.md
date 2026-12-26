# mps-test — the mirror and the guards

**Index** [agent-map.md](../../agent-map.md) · **neighbours** every crate: this is where their tests live

**Owns** every test in the repository: one folder per crate, one Cargo feature per folder, `default` =
all. 124k lines, 255 files, 2,848 generated test items. A source crate never carries a `#[cfg(test)]`.

**Entry** [lib.rs](../../../crates/mps-test/src/lib.rs) — one `pub mod` tree per crate.

## Where the mirror of each crate lives

| folder | feature | mirrors |
| --- | --- | --- |
| `formula/` | always on | `mps-formula/src` |
| `molecular/` | `molecular` | `mps-molecular/src` |
| `rapier/` | `core` | `mps-core/src/rapier` |
| `cosmos/` | `cosmos` | `mps-cosmos/src` (minus `lib.rs`, `ffi.rs`) |
| `arena/` | `arena` | `mps-arena/src` |
| `mode_abi/` | `mode_abi` | `mps-mode-abi/src` |
| `unsafe_/` | `unsafe_` | `mps-unsafe/src` |
| `ffm/` | `ffm` | `mps-ffm/src` |
| `jni/` | `jni` | `mps-jni/src` + the Java fixtures |
| `gpu/` | `gpu` | the dispatcher and the contract |
| `web/` | `web` | the site's locale files |
| `guards/` | `guards` | repository-wide scans |

The rule ([verify_module_mirror.rs](../../../crates/mps-test/src/guards/verify_module_mirror.rs)) is
computed from directory listings:

```text
formula/ == files(mps-formula/src) - names also present in mps-core/src/rapier
rapier/  == files(mps-core/src/rapier) + documented test-only extras
arena/   == files(mps-arena/src)   - lib.rs
unsafe_/ == files(mps-unsafe/src)  - lib.rs
cosmos/  == files(mps-cosmos/src)  - lib.rs, ffi.rs
gpu/     == every dispatcher module has a mirror file that references it
```

So a new formula module whose name `rapier/mod.rs` also re-exports is mirrored under `rapier/`, not
`formula/`. A new module needs the mirror file **and** its `pub mod` line in the right tree.

## The seven guards

| guard | pins |
| --- | --- |
| [verify_module_mirror.rs](../../../crates/mps-test/src/guards/verify_module_mirror.rs) | every source module has a mirror, and the file/directory shape agrees |
| [no_inline_cfg_test.rs](../../../crates/mps-test/src/guards/no_inline_cfg_test.rs) | no `#[cfg(test)]` in a source crate |
| [verify_ffi_guard.rs](../../../crates/mps-test/src/guards/verify_ffi_guard.rs) | every FFI entry has a panic barrier |
| [verify_metrics_sync.rs](../../../crates/mps-test/src/guards/verify_metrics_sync.rs) | `metrics.rs` equals a fresh scan |
| [readme_metrics.rs](../../../crates/mps-test/src/guards/readme_metrics.rs) | both README scale tables come from `metrics.rs` |
| [docs_index_consistency.rs](../../../crates/mps-test/src/guards/docs_index_consistency.rs) | every `devlog/` page is reachable from [main.md](../../main.md); links resolve; every document the docs name exists; prose counts match `metrics.rs` |
| [comment_language.rs](../../../crates/mps-test/src/guards/comment_language.rs) | no CJK prose under `crates/` (string data is allowed; the Java fixtures ratchet down) |

## Also in this crate

- [build.rs](../../../crates/mps-test/build.rs) turns every declaration in the generated C headers into
  a link-time `extern "C"` reference, so a stripped symbol fails the **link** instead of a host load.
  Names that only exist with a feature are listed in `FEATURE_GATED`, and that list is itself asserted
  against the headers.
- [tests/handle_release.rs](../../../crates/mps-test/tests/handle_release.rs) is a separate binary with
  a counting allocator, proving a destroyed Cosmos handle releases the real object.

## Prove it

Yourself: for a docs / mirror / language / metrics change,

```powershell
cargo test -p mps-test --no-default-features --features guards
```

For one crate: `cargo test -p mps-test --no-default-features --features cosmos` (the feature pulls in
everything upstream of that crate).

## Change it

1. New source module → mirror file with the same name, `pub mod` in the right tree of
   [lib.rs](../../../crates/mps-test/src/lib.rs).
2. New behaviour → a test that asserts a number or an invariant, not just "the entry point returned
   success".
3. New test count → `cargo run -p xtask -- dump-metrics` and `... -- readme-metrics`; see
   [gate](../contracts/gate.md).
4. One folder per feature: do not add a test to a folder whose feature is off in that crate's CI job.
