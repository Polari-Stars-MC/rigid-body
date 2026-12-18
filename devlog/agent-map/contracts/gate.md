# The gate and the generated artifacts

**Index** [agent-map.md](../../agent-map.md) · read this before you run the acceptance command or touch
a generated file.

## Generated artifacts — never hand-edit

| artifact | generator | checked by |
| --- | --- | --- |
| [metrics.rs](../../../crates/mps-web/src/metrics.rs) | `cargo run -p xtask -- dump-metrics` (`--check` reads only) | `metrics` step, [verify_metrics_sync](../../../crates/mps-test/src/guards/verify_metrics_sync.rs) |
| the marked scale tables in both READMEs | `cargo run -p xtask -- readme-metrics` | `readme-metrics` step, [readme_metrics](../../../crates/mps-test/src/guards/readme_metrics.rs) |
| [rigid_body.h](../../../crates/mps-core/include/rigid_body.h), [cosmos.h](../../../crates/mps-cosmos/include/cosmos.h), [mps_unsafe.h](../../../crates/mps-unsafe/include/mps_unsafe.h) | cbindgen, from each crate's `build.rs` | `headers`, `headers-cc`, `abi-audit` |
| Java value classes | `cargo run -p xtask -- gen-java` | `javagen` |
| the canonical Java `native` list | `cargo run -p xtask -- gen-java-natives` | the JNI signature guard |

Rule of thumb: **a change that adds or removes a test, a JNI entry or a C export** also runs
`dump-metrics` **and** `readme-metrics`.

## The acceptance command

```powershell
cargo run -p xtask -- verify            # one command, one exit code
cargo run -p xtask -- verify --list     # the 12 steps and their commands
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| step | content |
| --- | --- |
| `fmt` | rustfmt over the workspace members only (**never `--all`**) |
| `clippy` | `--all-targets -D warnings` |
| `features` | `--all-features -D warnings` (the gated ABI surface is compiled by nothing else) |
| `test` | the full default-feature suite |
| `build-release` | release build; regenerates both headers through cbindgen |
| `headers` | generated headers are byte-identical to a fresh build |
| `headers-cc` | both headers compile in one translation unit; the feature-gated notice matches the ABI guard's allowlist |
| `metrics` | `metrics.rs` matches the generator |
| `javagen` | regenerate the Java value classes and compile them with `javac` |
| `web-audit` | 9 checks over the site ([mps-web](../web/mps-web.md)) |
| `abi-audit` | every header declaration resolves to a Rust export in the owning crate |
| `readme-metrics` | both README scale tables still carry the generated counts |

CI splits the same checks per crate ([.github/workflows](../../../.github/workflows)); the gate is the
whole-workspace view. A missing `cc` / `javac` on the host is a **failure that names the tool**, not a
pass.

## When the gate is red

1. Read the failing step, not the whole log; each step prints one line per failure.
2. `headers` / `abi-audit` → the header and the sources disagree; rebuild, do not edit the header.
3. `metrics` / `readme-metrics` → run the generator, commit the generated file.
4. `test` → the guard that failed names its rule; see [traps](traps.md) and
   [mps-test](../test/mps-test.md).
