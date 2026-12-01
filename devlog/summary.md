# SUMMARY

Segment summaries. **The docs/evidence/ record directory is retired** — its 17 records are
condensed here, one line each: what is proven, and the command that proves it. The full
records are gone deliberately; a claim nobody can re-run is not evidence, and the command
is the durable part. Per-change narrative belongs in [CHANGE_LOG.md](CHANGE_LOG.md).

## How to use this file

- **Before claiming a behaviour is pinned**, find it here and re-run the command. If it is not
  here, it is not pinned — write a test before writing the claim.
- Append a new segment at the bottom when a batch of work lands. Do not rewrite old segments:
  they are a record of what was true then.
- Anything that needs a number for *today* points at a generated artefact instead.

## Evidence index (retired docs/evidence/)

| What is proven | Re-run with |
| --- | --- |
| ABI versions stay compatible | `cargo test -p mps-test arena_compat` |
| Library composition trade-offs (ADR-0044 data source) | `cargo test -p mps-test --release --lib -- precision_ladder --ignored --nocapture` |
| Adaptive-substep convergence (A2) | `cargo test -p mps-test --release --lib -- tolerance_scan --ignored --nocapture` |
| Cross-engine performance vs Jolt | `cargo test -p mps-test --release -- --ignored engine_benchmark_vs_jolt_protocol --nocapture` |
| Error codes agree on both sides | `cargo test -p mps-test error_consistency` |
| Exact-arithmetic option survey (fractions / lazy / symbolic) | `cargo test -p mps-test --release --lib -- precision_ladder --ignored` |
| f128 compatibility gate (ADR-0047 data source) | `cargo build --manifest-path target/tmp/f128check/Cargo.toml` |
| hyperreal feasibility (ADR-0042 data source) | `see CHANGE_LOG 0042 - not re-runnable, crate removed from deps` |
| Lazy shared exact values (ADR-0045 data source) | `cargo test -p mps-test --release --lib -- precision_ladder --ignored` |
| Lossless precision methods (ADR-0046 data source) | `cargo test -p mps-test --lib precision_ladder::tests::lossless -- --nocapture` |
| Documentation site counts | `cargo run -p xtask -- dump-metrics` |
| Module mirroring holds | `cargo test -p mps-test verify_module_mirror` |
| Numeric domains are enforced | `cargo test -p mps-test ballistic_coefficient_checked` |
| Numeric drift and stability (A1 + A3) | `cargo test -p mps-test --release --lib -- drift_matrix --ignored --nocapture` |
| Per-body simulation domains and fracture (B1 + B2) | `cargo test -p mps-test --release --lib -- domain_freeze_step_cost --ignored --nocapture` |
| Real physics phenomena (terminal velocity, Hohmann, energy) | `cargo test -p mps-test --lib -- drag_terminal_velocity --nocapture` |
| world_step timing matrix | `cargo test -p mps-test --release --lib -- --ignored world_step --nocapture` |

> Timings live in docs/CAPABILITY_MAP.md and crates/mps-web/src/metrics.rs, never here.
