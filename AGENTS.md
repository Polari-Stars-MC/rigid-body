# AGENTS.md

Agent entry point for this repo. **This is a sectioned index, not a manual** — read only the slice you need.

Read order: **§1 summary** first (`L13-59`, ~47 lines) — that alone tells you what the project is. Then look up your task in **§2 map** to get exact line ranges, and read only that range. Skim **§3 hard rules** (21 one-liners) before touching code.

> **Language policy.** This file is in English because it is the agent-facing contract and English reads unambiguously for identifiers-heavy text. **It is not a token optimisation** — measured, English is ~2% *cheaper* than the Chinese version, which is noise. The real saving came from restructuring this file into a sectioned index (opening cost 3,387 → 692 tokens), and that would have worked in either language.
>
> The `docs/` tree stays in Chinese. It is human-facing prose, read selectively, and translating it would trade a one-off win for a permanent review burden. Do not "helpfully" translate `docs/` to match this file.

---

# §1 Project summary (read this much at minimum)

`mps` (Motion Physics System) is a Rust workspace, version `0.1.4`, edition `2024`, **10 crates**. It wraps the path-dependency vendored `rapier3d-f64` behind a stable C ABI, then exposes it to out-of-repo Java hosts via JNI / FFM. `rapier/` is a **separate workspace**; the root `Cargo.toml` `exclude` already keeps it and `docs/` out.

## 1.1 Three worlds

| Layer | Crate | In one line |
| --- | --- | --- |
| Formulas | `mps-formula` | Pure functions. **No** Rapier / handles / arena |
| General physics | `mps-core` | Rigid bodies, joints, collision, queries + C ABI |
| Space world | `mps-cosmos` | Standalone: celestial gravity, frame hierarchy, universe domains. **Must not** depend on `mps-core` |
| Boundary | `mps-jni` | The `mps.dll` / `libmps.so` Java actually loads |

Dependencies flow one way only: `mps-formula → mps-core / mps-cosmos → mps-jni`.

## 1.2 Cosmic scale (the core design of `mps-cosmos`)

Eight-level frame hierarchy: `Universe(0) → Domain(1) → Galaxy(2) → Sector(3) → Barycenter(4) → Star(5) → Planet(6) → Satellite(7)`.

- **Domain** = `BigInt` lattice, edge `2^80 m`. The whole Milky Way occupies **0.078%** of one domain.
- **Sector** = `i128` lattice, edge `2^53 m ≈ 0.95 ly`. The entire solar system fits inside **one** sector.
- Precision invariant: **frame-local coordinates are authoritative**; `RigidBody::translation()` is only a root-frame cache view. Force laws take `Offset` (relative quantities) only, never absolute coordinates.
- Acceptance bar: the same orbit at the origin and at 4.2 ly must be **bit-identical** (`precision_at_scale`).

## 1.3 Preset data

| Module | Contents |
| --- | --- |
| `mps-formula::ephemeris` | 9 solar-system bodies; JPL Table 1 elements + rates |
| `mps-formula::ephemeris_bodies` | 22 moons + 6 dwarf planets / asteroids |
| `mps-formula::galaxy_data` | 30 nearby stars / 25+ sectors (indices **derived**, never hardcoded) |
| `mps-formula::stellar_bodies` | Star → `CelestialBody` (`GM = mass × SUN_GM`, single constant source) |
| `mps-formula::exoplanets` | 11 exoplanets with complete elements |
| `mps-cosmos::galaxy` / `::exoplanets` | Data → frame tree (one Sector per region; no invented planets) |

## 1.4 Current size (**never hand-copy into prose**)

Generated artefacts are authoritative, not this file:

```text
cargo run -p xtask -- dump-metrics     → crates/mps-web/src/metrics.rs (18 constants)
cargo run -p xtask -- capability-map   → docs/CAPABILITY_MAP.md (per-module entry/JNI/test coverage)
```

`docs_index_consistency` cross-checks test counts and entry counts appearing in this file, `README.md`, and `ARCHITECTURE.md` — a wrong number turns it red.

---

# §2 Documentation map (find X, read this slice only)

| If you need to… | Read |
| --- | --- |
| Touch crate boundaries / world stepping / handles / FFI surface | [ARCHITECTURE.md](docs/ARCHITECTURE.md) — **all 112 lines**; or just: three layers L29-79, ABI surface L80-97 |
| Add a dependency / error code / generated artefact / feature / test | [BOUNDARY.md](docs/BOUNDARY.md): dependencies L8-35, two error channels L36-60, ABI compat L61-74, handles & memory L75-82, features L83-94, test boundary L95-103, generated artefacts L104-117, numerics L118-124, doc boundary L125-131 |
| Decide "do it now or not yet" | [ROADMAP.md](docs/ROADMAP.md): current state L5-21, **still open** L22-53 (each with an executable criterion), explicitly not doing L54-77, changing the roadmap L78-80 |
| Change a recorded decision | [CHANGE_LOG.md](devlog/CHANGE_LOG.md) — 63 decisions plus everything since, grouped by area |
| Claim a behaviour is pinned | [summary.md](devlog/summary.md) — what is proven, with the command to re-run it |
| See what is queued / what just finished | [plan.md](devlog/plan.md) — live queue, every line timestamped; finished items archive to [plan-completed.md](docs/plan-completed.md) |
| Resume after an interruption | [CHECKPOINT_RECOVERY.md](docs/CHECKPOINT_RECOVERY.md): log on start L5-13, artefact diff L14-32, inspect worktree first L33-47, safe stop states L48-57, perf matrix L58-63, doc tasks L64-70 |
| Change any C ABI | [CAPABILITY_MAP.md](docs/CAPABILITY_MAP.md) — **generated**: authoritative list of the six places, plus the "change recipe" at the end |
| Read a tour of one `mps-core` source file | [mps-core.md](docs/mps-core.md) → then `docs/mps-core/<file>.md` |
| Follow a `§N` from a source comment | [DESIGN.md](DESIGN.md) (`§3.2` error channels, L5-7), [OPTIMIZATION.md](OPTIMIZATION.md) (`§1`–`§13`, `§N1`–`§N8`). **Section numbers are gate anchors — never renumber** |

## 2.1 Space-related decisions quick reference

| Id | In one line |
| --- | --- |
| [0048](devlog/CHANGE_LOG.md) | Force laws take relative quantities, never absolute coordinates |
| [0050](devlog/CHANGE_LOG.md) | Frame-local is authoritative; `translation` is a cache |
| [0051](devlog/CHANGE_LOG.md) | Rotating frames: Coriolis + centrifugal, one level only |
| [0054](devlog/CHANGE_LOG.md) | The eight-level hierarchy standard |
| [0055](devlog/CHANGE_LOG.md) | Sector = `i128` uniform lattice, 16-byte big-endian two's complement across languages |
| [0056](devlog/CHANGE_LOG.md) | Universe domain = `BigInt` lattice + load/unload |
| [0057](devlog/CHANGE_LOG.md) | Timestamp = `i64` **microseconds** |
| [0058](devlog/CHANGE_LOG.md) | World snapshot: save → restart → keep running |
| [0059](devlog/CHANGE_LOG.md) | **Solar-system proper** preset ephemeris (split; see below) |
| [0060](devlog/CHANGE_LOG.md) | `recenter` refuses to run in a framed world |

The former per-decision page tree (63 files, 372 KB) and per-evidence page tree (17 files, 80 KB) were **retired on 2026.8.28**. Decisions now live in [CHANGE_LOG.md](devlog/CHANGE_LOG.md) (grouped by area, one entry each, append-only); evidence claims in [summary.md](devlog/summary.md) (one row per claim + the command to re-run it). The legacy `NNNN` labels survive inside CHANGE_LOG, so an old reference still maps to a meaning even though the pages are gone.

---

# §3 Hard rules (21 lines, skim before editing)

**Layering & dependencies**

1. Formula functions map input to output only. Reading bodies, applying forces, stepping — those live in `mps-core` / `mps-cosmos`.
2. `mps-cosmos` **must not** depend on `mps-core`; `mps-formula` must not depend on either.
3. Never merge `rapier/` into this workspace, and never edit it to accommodate the layers above — unless the task is explicitly fixing the vendored fork.

**C ABI**

4. Names are `module_verb`, snake_case. **Published names, parameters, failure sentinels, and `_flag` variants stay unchanged**; breaking them requires a new CHANGE_LOG entry.
5. **Never** add a parameter to a published C ABI entry — need new semantics, add a new entry.
6. Every `extern "C"` entry must be wrapped in `ffi_guard` (`catch_unwind`). Release profile `panic` must stay `"unwind"`.
7. Handles: worlds and builders are opaque pointers; bodies/colliders/joints are packed `u64`. **Never** send Rapier types across the ABI.

**Error codes**

8. `u32`: `ERR_OK=0` … `ERR_INTERNAL=6`. `mps-formula` and `mps-core` **each declare them literally** (cbindgen does not follow `pub use`) — change one, change the other.
9. Pure-formula numeric-domain errors go through `FormulaError`, not the thread-local error slot; the FFI boundary maps them to `ERR_*`.

**Testing**

10. **No `#[cfg(test)]` in source crates.** All integration tests live in `mps-test`, mirroring source modules.
11. Adding a submodule to `mps-core` / `mps-cosmos` / `mps-formula` requires a mirrored file in `mps-test`, declared with `pub mod` in the **correct block** of `crates/mps-test/src/lib.rs` (cosmos vs rapier). `verify_module_mirror` checks two things: filename mirroring, and that every test file is declared (an undeclared file is never compiled).
12. If it cannot be moved, make the item `pub` and say why in a comment (`registry.rs` is the worked example).
13. **Mutation-verify every new guard**: revert the protected code and confirm the test turns red (expect `MUT=101`). A guard that has never been red does not prove anything.

**Generated artefacts**

14. After changing an FFI surface that reaches a header, rebuild and commit `crates/mps-core/include/rigid_body.h` and `crates/mps-cosmos/include/cosmos.h`. **Do not hand-edit**; CI diffs these two on Linux only.
15. After changing test / JNI / core FFI counts, run `dump-metrics` and commit `crates/mps-web/src/metrics.rs` (18 constants).
16. **Do not hand-edit** `include/*.h`, `metrics.rs`, or xtask-generated Java.
17. When adding documentation, add a row to whichever index owns it (`docs/README.md` / `docs/mps-core.md`); decisions go to `devlog/CHANGE_LOG.md` and evidence to `devlog/summary.md` — otherwise `docs_index_consistency` goes red.

**Everything else**

18. `default = []`. `anvilkit-bridge`, `relative-force`, `profiler` are not in the default set; do not enable `--all-features` just to make something compile.
19. Format: `rustfmt.toml` (edition 2024, width 100, 4 spaces). Abbreviations in doc comments follow `clippy.toml`'s `doc-valid-idents`.
20. Commit messages are **not** Conventional Commits. Use a date stamp (e.g. `2026.8.27`) or one short sentence.
21. Never silence these guards: `error_consistency`, `verify_module_mirror`, `verify_metrics_sync`, `arena_compat`, `version_consistency`, `verify_ffi_guard`, `docs_index_consistency`, `no_inline_cfg_test`.

---

# §4 Commands

**Before starting**, run `cargo run -p xtask -- verify --list` — the eight steps it prints are the whole acceptance surface.

```text
cargo run -p xtask -- verify               # the single acceptance entry, one exit code
cargo run -p xtask -- verify --keep-going  # see every failing step at once
cargo run -p xtask -- verify --skip test   # skip the test re-run on long iterations
```

Eight steps: `fmt` / `clippy` / `test` / `build-release` / `headers` / `metrics` / `capability-map` / `web-audit`, mirroring `.github/workflows/ci.yml`.

⚠️ **The `fmt` step parses package names live from the root `Cargo.toml` members** and then pins each with `-p`. **Do not change it back to `cargo fmt --all --check`**: newer rustfmt follows path dependencies and drags vendored `rapier/` and `parry/` into `--all`, reformatting fork code under this repo's `rustfmt.toml` and breaking CHANGE_LOG-0008's patch discipline (commit `52a4b59` fixes exactly this).

Single steps, for debugging only:

```text
cargo test -p mps-test <name>           # do not run the whole suite without a reason
cargo build --release -p mps-jni        # the library Java loads
cargo run -p xtask -- dump-metrics      # regenerate metrics.rs only
cargo run -p xtask -- capability-map    # regenerate docs/CAPABILITY_MAP.md only
```

**Known Windows pitfalls on this machine** (these block full `clippy` / `test` / `build-release`):

- `ring v0.17.14`'s build script needs a C compiler (`cl: command line error D8050`). When blocked, fall back to **per-crate** commands.
- Never write to `%TEMP%` in tests (`Os { code: 5, PermissionDenied }`); use `CARGO_MANIFEST_DIR/../../target/...`.
- This machine uses the GNU toolchain (`stable-x86_64-pc-windows-gnu`). Don't switch to MSVC without a working `link.exe`.

---

# §5 Where CI differs from local

CI (`.github/workflows/ci.yml`) runs the same default features on Ubuntu / Windows / macOS, plus:

- `git diff --exit-code` on both headers (Linux only)
- `git diff` after `dump-metrics`
- `python3 crates/mps-web/scripts/web_audit.py`
- a `jni-smoke` job: a real JVM loads the cdylib and runs the **7** fixtures under `crates/mps-test/java/`

⚠️ **Changing a JNI signature means changing the fixture** — a green Rust suite does not imply a green CI. `jni-smoke` and the cross-OS matrix **only run in CI**; `xtask verify` cannot cover them.

---

# §6 Rules for this index itself

- **§1 is a stable summary**: editing it means the project's positioning changed.
- **§2 line numbers drift**: update them when you restructure a doc. `docs_index_consistency` verifies link reachability, not line accuracy — **this one is on you**.
- **Every §3 rule must map to a guard or an explicit manual discipline**: before adding one, ask "who turns red when this is violated?" A rule with no answer rots into folklore — leave it out.
- **§1.4 numbers are never hand-copied**: always point at the generated artefacts.
