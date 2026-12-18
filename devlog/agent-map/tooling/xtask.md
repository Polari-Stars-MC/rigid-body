# xtask — the gate and the generators

**Index** [agent-map.md](../../agent-map.md) · **category** tooling · **neighbours** [mps-build-common](mps-build-common.md), [mps-bindgen-macro](mps-bindgen-macro.md), [gate](../contracts/gate.md)

**Owns** the single acceptance command and every generated file's writer. 6.5k lines, `publish =
false`, no library target — nothing depends on it, and that is why the guards duplicate its scans.

**Entry** [main.rs](../../../crates/xtask/src/main.rs).

## Where things are

| subcommand | module | what it decides |
| --- | --- | --- |
| `verify` (12 steps) | [verify.rs](../../../crates/xtask/src/verify.rs) | the definition of "done" — see [gate](../contracts/gate.md) |
| `dump-metrics` (`--check`) | [main.rs](../../../crates/xtask/src/main.rs) | `crates/mps-web/src/metrics.rs` |
| `readme-metrics` | [readme_metrics.rs](../../../crates/xtask/src/readme_metrics.rs) | the marked scale tables in both READMEs |
| `gen-java` | [gen_java.rs](../../../crates/xtask/src/gen_java.rs) | Java value classes from `#[java_struct]` / `#[java_enum]` |
| `gen-java-natives` | [gen_java_natives.rs](../../../crates/xtask/src/gen_java_natives.rs) | the canonical `native` declaration list |
| `web-audit` | [web_audit.rs](../../../crates/xtask/src/web_audit.rs) | 9 site checks (i18n parity, anchors, nav, ids, stat numbers, API symbols, variable keys, placeholders, unused keys) |
| `abi-audit` | [abi_audit.rs](../../../crates/xtask/src/abi_audit.rs) | every symbol a generated header declares exists in the owning crate, with the same parameter count |

## Don't break

- **Report honestly.** A missing `cc` / `javac` is a failure that names the tool, not a pass; `--skip`
  keeps a skip visible in the summary instead of masquerading as a check.
- **Step order matters**: generated-artifact checks run after the builds, because cbindgen only writes
  a header from a `build.rs`.
- **`fmt` must not use `--all`** — the vendored `rapier/` has its own baseline.
- If a scan changes here, mirror it in the guard that duplicates it
  ([verify_metrics_sync.rs](../../../crates/mps-test/src/guards/verify_metrics_sync.rs),
  [readme_metrics.rs](../../../crates/mps-test/src/guards/readme_metrics.rs)); the duplication is
  deliberate, `xtask` has no lib target to depend on.

## Prove it

`cargo run -p xtask -- verify --list` prints the exact commands and their order. CI runs the same
steps, split per crate with the same `_crate.yml`
([.github/workflows](../../../.github/workflows)).

## Change it

1. New step → add it to `ALL_STEPS`, give it a description, mirror it in CI, and prove it fails when
   the artifact is stale.
2. New generator output → land it in the same commit as the generated file, and add it to
   [gate](../contracts/gate.md).
3. Re-run `cargo run -p xtask -- verify` end to end.
