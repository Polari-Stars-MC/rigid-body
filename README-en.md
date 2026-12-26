# mps — Motion Physics System

**mps** is both metres per second and Motion Physics System: a Rust workspace physics engine that runs double-precision rigid-body simulation and puts the world, bodies, collision, queries, events and the whole space domain behind a stable **C ABI**. A JVM host reaches it through the JNI cdylib (`libmps`) or through FFM; Rapier types never cross the boundary.

- Version **0.1.4**, edition 2024, **19 crates**, roughly 200k lines of Rust.
- Exactly two public surfaces: the generated C headers (`rigid_body.h`, `cosmos.h`, plus the optional `mps_unsafe.h` for a host that reaches the arenas through `sun.misc.Unsafe`) and the Java class `org.polaris2023.mps.MPSNative`.
- `rapier/` is a vendored Rapier fork with its own workspace, pulled in as a path dependency.

Chinese version: [README.md](README.md).

## Why f64

In long orbits, spaceflight and n-body work, f32 drift is not acceptable. Precision is the default, not a feature. The price is memory and some more expensive kernels, and that trade is deliberate.

## Layers

| Crate | What it does | What it does not do |
| --- | --- | --- |
| `mps-formula` | Pure formulas: numbers in, numbers out (classical mechanics, continua, chemistry, electrochemistry, circuits, optics, quantum, astrophysics, spaceflight, ...) | No Rapier, no handles, no arena, no physics world |
| `mps-molecular` | Molecular-layer particle evolution (Lennard-Jones, Coulomb, thermostat) and spring-damper coupling to rigid bodies | No rigid-body world and no C ABI; the `mps-core` adapter is optional |
| `mps-arena` | The shared-memory arena protocol on its own: header, command ring, segmented layout, hole bookkeeping, command wire format | No physics, no Rapier, no handle types — a payload is described by an `ArenaSpec`, not by this crate |
| `mps-mode-abi` | The access-mode bundle contract: the descriptor an optional mode library publishes (magic, ABI version, mode id, name, contract version) and the status codes the host refuses one with | No behaviour, no dependency, no symbol of its own — a type-only contract |
| `mps-core` | General rigid-body world + the `mps_*` C ABI (soft bodies, particles, fluids, fracture, articulation, queries, events, shared-memory arena, chemistry vessel templates, motor circuits) | Never sends solver types across the ABI |
| `mps-cosmos` | Standalone space world + the `cosmos_*` C ABI (eight-level frames, celestial gravity, orbits, flight, domain/sector lattices) | Must not depend on `mps-core` |
| `mps-unsafe` | The metadata surface and the generated Java accessor for hosts that read the arenas through `sun.misc.Unsafe` (JDK 8 / Android; no FFM, no downcall) | No physics, no JNI, no arena of its own — it publishes offsets and one Java class pair |
| `mps-jni` | The cdylib a JVM loads (`[lib] name = "mps"`), exporting `Java_org_polaris2023_mps_*` | No physics logic |
| `mps-ffm` | ABI version probe + the formula-layer error channel | No JNI symbols |
| `mps-test` | Test mirror for the whole repo, one feature-gated folder per crate | Production crates carry no tests |
| `mps-web` | Dioxus SSR documentation site (zh-CN / en) | — |
| `mps-build-common` | The cbindgen invocation the three published headers share | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` markers that `gen-java` scans | Generates no runtime code |
| `xtask` | The acceptance gate and generators (`verify` / `dump-metrics` / `readme-metrics` / `gen-java` / `web-audit`) | — |

The loadable GPU stack: one type-only contract, one dispatcher and two device backends. None of
these is a dependency of the shipped libraries — they are built next to them and opened at run time
(`mps-core` → `mps-gpu` → a device backend), so a machine without a usable GPU still runs the whole
engine on the CPU.

| Crate | What it does | What it does not do |
| --- | --- | --- |
| `mps-gpu-abi` | The C contract of that stack: symbol names, the versioned structs, the device-symbol list | No device code, no dispatcher |
| `mps-gpu` | The dispatcher: the one library the host opens, forwarding to whichever backend exists | Does no device work itself |
| `mps-vulkan` | The only device backend: Vulkan through `ash`, kernels in f64, WGSL compiled to SPIR-V in process | No rapier types, no f32 path |
| `mps-cann` | The Huawei Ascend NPU backend (CANN / AscendCL): f64 emulated by three `f32` limbs, ranked before Vulkan | No rapier types; no kernel binary without the Ascend toolchain |

Dependencies are strictly one-way: `mps-formula` / `mps-mode-abi` / `mps-arena` ← `mps-core` / `mps-cosmos` ← `mps-molecular` / `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`. `mps-cosmos` must never depend on `mps-core`; the arena protocol belongs to neither, which is why it lives in `mps-arena`.

## Scale (current snapshot)

The numbers come from `cargo run -p xtask -- dump-metrics` (output: `crates/mps-web/src/metrics.rs`, never edited by hand) and move with the code; the table itself is synced in place by `cargo run -p xtask -- readme-metrics`:

<!-- metrics:begin -->
| Metric | Value |
| --- | --- |
| Workspace crates | 19 |
| Tests (`mps-test`, mirroring every crate) | 2924 |
| `mps-formula` submodules (disciplines + scientists) / public functions | 147 / 1132 |
| `mps-core` C exports (`pub extern "C"`) | 1162 |
| `mps-cosmos` C exports (`cosmos_*`) | 156 |
| `mps-formula` C exports | 163 |
| JNI entries (`MPSNative` methods) | 964 |
| Built-in celestial bodies / moons | 10 / 30 |
| Selectable gravity models / orbit integrators | 4 / 6 |
<!-- metrics:end -->

The test count tracks `#[test]` declarations in the source tree. The `cargo test` summary reports the actual passed, ignored and failed counts for each platform and feature selection.

## The space domain: eight frame levels

```text
Universe → Domain → Galaxy → Sector → Barycenter → StellarSystem → Planet → Satellite
    0         1        2        3        4              5            6          7
```

- In-frame coordinates are authoritative; `translation` is only a cache, and force laws consume only `Offset`.
- `Anchored` binds a position to its `FrameId` in one type, so a `(frame, coordinate)` pair never travels as two arguments again.
- The star domain spans 2^53 m; the universe uses arbitrary-precision integer lattices ("universe domain number 10^40" is nameable). Big numbers live in save files, not on the runtime path.
- Cross-frame queries go through the exact integer lattice; when it cannot resolve one it returns `COSMOS_FRAME_PRECISION_EXHAUSTED` instead of a plausible-looking number.
- Belts and comet orbits are an orbit family plus a seed, derived deterministically per index on demand, with no per-particle coordinates stored.

## The C ABI contract

- **The generated headers are the only authority**: `crates/mps-core/include/rigid_body.h` and `crates/mps-cosmos/include/cosmos.h` come from cbindgen, never from an editor.
- Every `extern "C"` is wrapped in `ffi_guard`: a panic becomes an `ERR_*` code at the boundary instead of killing the host (which is why `panic = "unwind"` is a hard requirement).
- Published symbol names and parameters do not change; extensions arrive as new symbols or `_with` variants.
- The top-level ABI version lives in `mps-ffm::ABI_VERSION` (currently **5**); a host compares it right after loading.
- `mps-core`, `mps-jni` and `mps-ffm` enable only `arena` by default. `mps-core` leaves `anvilkit-bridge`, `relative-force` and `profiler` off; `mps-jni` forwards only the first two optional features. With `--no-default-features`, the published arena symbols remain but calls explicitly report `ERR_UNSUPPORTED`. The `anvilkit-bridge` / `relative-force` exports are listed separately at the top of the headers and cross-checked against the test-side allowlist.
- Archives and snapshots carry a version; an unreadable archive is refused explicitly rather than turned into a plausible-looking empty world.
## Working examples and tutorials

The full practical material lives on the documentation site (`crates/mps-web`); the README keeps the overview, the layers, the C ABI contract and the acceptance gate. The site is organised in three groups:

- **Recipes**: the smallest closed loop, the arena hot loop, per-body change detection, and the field notes.
- **Working examples**: arena segments and access modes, plus cosmos, formulas, pipelines, queries, characters, vehicles, trigger zones, fracture, voxels, events and recording.
- **Tutorials**: eight solar-system simulations, a three-stage rocket to orbit, and the dust-cloud spectrum bench.

The site is one SSR page with English and Chinese text; run `cargo run -p mps-web` locally, and one page per file under `crates/mps-web/src/pages/`.

## Build and acceptance

```powershell
git submodule update --init --recursive      # first clone: rapier is a submodule
cargo run -p xtask -- verify                  # the single gate, one exit code
cargo run -p xtask -- verify --list           # list the ten steps and their commands
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| Step | What it does |
| --- | --- |
| `fmt` | rustfmt over the 16 workspace members only (**never `--all`**: the vendored fork has its own baseline) |
| `clippy` | `--all-targets -D warnings` |
| `features` | `--all-features -D warnings` (the only build that compiles the gated ABI surface) |
| `test` | The full default-feature suite |
| `build-release` | Release build, which also regenerates both headers through cbindgen |
| `headers` | Generated headers are byte-identical to a fresh build |
| `headers-cc` | Both headers compile in one translation unit, and the gated-export notice matches the ABI guard |
| `metrics` | `metrics.rs` matches its generator |
| `javagen` | Regenerates the Java value classes and actually runs `javac` over them |
| `web-audit` | i18n key parity, in-page anchors, stat-number hygiene |

The artifact steps run after the builds on purpose: a stale header only becomes visible once something had the chance to rewrite it. The other subcommands are `dump-metrics`, `gen-java [out]` and `web-audit`.

## CI

- One path-filtered workflow per crate (`ci-core` / `ci-cosmos` / `ci-ffm` / `ci-jni` / `ci-web`) sharing `_crate.yml`; a job tests its crate plus every crate upstream of it, so only what a change touches runs.
- `ci-jni` adds the JVM side: a real `System.load` of the cdylib plus the fixtures under `crates/mps-test/java/`.
- Nightly: `nightly` (feature matrix, the `#[ignore]`d long-run drift tests, dependency audit) and `sanitizers` (Miri + ASAN over the raw-pointer paths in `shared_arena`, `bridge` and the handle registry).
- `pages` publishes the static `mps-web` export to GitHub Pages; the base path comes from `base_path`, so a fork needs no hard-coded edit.

## Documentation and process

- Online docs: `crates/mps-web`, a single SSR page in Chinese and English (`?lang=zh-CN` / `?lang=en`).
- `devlog/POA.md`: the idea and plan list; everything unfinished is recorded there.
- `devlog/main.md`: the change index (`log: <date> <one sentence>`), with one timestamped entry per change under `devlog/logs/`.
- [AGENTS.md](AGENTS.md): the hard and recommended rules for agents (tests live only in `mps-test`, every `extern "C"` goes through `ffi_guard`, published ABIs do not change, generated files are not hand-edited, commit and log formats).

## Current state

- The ten-step gate passes locally; the latest run and its reasons are recorded in `devlog/main.md`.
- The particle pipeline and the Tyndall spectral surface now have a JNI mirror (48 entries; the guard tests cover the dense-id contract, force-field registration, the GPU policy and backend report, SoA read-back and the scattering read-out). Shard-parallel `world_step`, whether the pose mirror becomes the default read path, and a JNI entry for `cosmos_hill_radius_for` are still unchecked in `devlog/POA.md`.
