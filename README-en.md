# mps — Motion Physics System

**mps** is both metres per second and Motion Physics System: a Rust workspace physics engine that runs double-precision rigid-body simulation and puts the world, bodies, collision, queries, events and the whole space domain behind a stable **C ABI**. A JVM host reaches it through the JNI cdylib (`libmps`) or through FFM; Rapier types never cross the boundary.

- Version **0.1.4**, edition 2024, **10 crates**, roughly 200k lines of Rust.
- Exactly two public surfaces: the generated C headers (`rigid_body.h`, `cosmos.h`) and the Java class `org.polaris2023.mps.MPSNative`.
- `rapier/` is a vendored Rapier fork with its own workspace, pulled in as a path dependency.

Chinese version: [README.md](README.md).

## Why f64

In long orbits, spaceflight and n-body work, f32 drift is not acceptable. Precision is the default, not a feature. The price is memory and some more expensive kernels, and that trade is deliberate.

## Layers

| Crate | What it does | What it does not do |
| --- | --- | --- |
| `mps-formula` | Pure formulas: numbers in, numbers out (classical mechanics, continua, optics, quantum, astrophysics, spaceflight, ...) | No Rapier, no handles, no arena, no physics world |
| `mps-core` | General rigid-body world + the `mps_*` C ABI (soft bodies, particles, fluids, fracture, articulation, queries, events, shared-memory arena) | Never sends solver types across the ABI |
| `mps-cosmos` | Standalone space world + the `cosmos_*` C ABI (eight-level frames, celestial gravity, orbits, flight, domain/sector lattices) | Must not depend on `mps-core` |
| `mps-jni` | The cdylib a JVM loads (`[lib] name = "mps"`), exporting `Java_org_polaris2023_mps_*` | No physics logic |
| `mps-ffm` | ABI version probe + the formula-layer error channel | No JNI symbols |
| `mps-test` | Test mirror for the whole repo, one feature-gated folder per crate | Production crates carry no tests |
| `mps-web` | Dioxus SSR documentation site (zh-CN / en) | — |
| `mps-build-common` | The cbindgen invocation both headers share | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` markers that `gen-java` scans | Generates no runtime code |
| `xtask` | The acceptance gate and generators (`verify` / `dump-metrics` / `gen-java` / `web-audit`) | — |

Dependencies are strictly one-way: `mps-formula` ← `mps-core` / `mps-cosmos` ← `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`. `mps-cosmos` must never depend on `mps-core`.

## Scale (current snapshot)

The numbers come from `cargo run -p xtask -- dump-metrics` (output: `crates/mps-web/src/metrics.rs`, never edited by hand) and move with the code:

| Metric | Value |
| --- | --- |
| Workspace crates | 10 |
| Tests (`mps-test`, mirroring every crate) | 2086 |
| `mps-formula` submodules (disciplines + scientists) / public functions | 147 / 938 |
| `mps-core` C exports (`pub extern "C"`) | 1097 |
| `mps-cosmos` C exports (`cosmos_*`) | 121 |
| `mps-formula` C exports | 163 |
| JNI entries (`MPSNative` methods) | 780 |
| Built-in celestial bodies / moons | 10 / 30 |
| Selectable gravity models / orbit integrators | 4 / 6 |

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
- The top-level ABI version lives in `mps-ffm::ABI_VERSION` (currently **4**); a host compares it right after loading.
- Default features are empty; the `anvilkit-bridge` / `relative-force` / `gpu` exports are listed separately at the top of the headers and cross-checked against the test-side allowlist.
- Archives and snapshots carry a version; an unreadable archive is refused explicitly rather than turned into a plausible-looking empty world.

## Working examples

These are written against the current headers and the current JNI surface; an ABI change has to move them too (the `headers-cc` step of `xtask verify` catches a header that disagrees first).

### 1. Smallest closed loop: drop a ball (Java / JNI)

JNI symbols are `Java_org_polaris2023_mps_MPSNative_<method>`, so the class declaring the natives must be exactly `org.polaris2023.mps.MPSNative` — a wrong package only shows up at run time as `UnsatisfiedLinkError`.

```java
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

public final class MPSNative {
    private static final int DYNAMIC = 0;          // BodyStatus_Dynamic

    public static native long worldCreate(double gx, double gy, double gz);
    public static native void worldDestroy(long world);
    public static native void worldStep(long world, double dt);
    public static native long rigidBodyBuilderCreate(int status);
    public static native void rigidBodyBuilderSetTranslation(long builder, double x, double y, double z);
    public static native long rigidBodyBuilderBuild(long builder);
    public static native long worldInsertRigidBody(long world, long memory_handle);
    public static native long colliderBuilderCreateSphere(double x, double y, double z, double radius);
    public static native long colliderBuilderBuild(long builder);
    public static native long worldInsertColliderWithParent(long world, long memory_handle, long parent);
    public static native void rigidBodyGetTranslationOut(long world, long body, long out_translation);
    public static native int abiLastErrorCode();

    public static void main(String[] args) {
        System.load(args[0]);                      // libmps.so / mps.dll / libmps.dylib

        long world = worldCreate(0, -9.81, 0);      // gravity along -y
        long builder = rigidBodyBuilderCreate(DYNAMIC);
        rigidBodyBuilderSetTranslation(builder, 0, 10, 0);
        long body = worldInsertRigidBody(world, rigidBodyBuilderBuild(builder));   // builder ownership transfers
        worldInsertColliderWithParent(
                world, colliderBuilderBuild(colliderBuilderCreateSphere(0, 0, 0, 0.5)), body);

        try (Arena arena = Arena.ofConfined()) {
            MemorySegment p = arena.allocate(24);   // Vec3 = 3 x f64
            for (int i = 0; i < 240; i++) {
                worldStep(world, 1.0 / 60.0);
                if (abiLastErrorCode() != 0) {      // rejected: dt <= 0, NaN, or above 1 s
                    throw new IllegalStateException("step rejected: " + abiLastErrorCode());
                }
            }
            rigidBodyGetTranslationOut(world, body, p.address());
            System.out.printf("y = %.3f m%n", p.get(ValueLayout.JAVA_DOUBLE, 8));
        } finally {
            worldDestroy(world);
        }
    }
}
```

```powershell
cargo build --release -p mps-jni                          # artifact: [lib] name = "mps"
javac -d out MPSNative.java
java -cp out org.polaris2023.mps.MPSNative "$PWD/target/release/libmps.so"
```

`world_step` returns `void`: a rejected step has no return value, only the error slot (`abiLastErrorCode()`). That slot is thread-local and **per cdylib** — with both `mps-jni` and `mps-ffm` loaded, read it from the library that produced the error.

### 2. Hot loop: the shared-memory arena (one JNI call per frame)

Force writes and state reads touch one block of memory directly; `world_step` is the only JNI call. The command protocol is **v3**: a 64-byte slot (`cmd_type@0`, `body_index@4`, `a0..a6@8..64`), and bits 16..32 of `flags` must declare the protocol version (`MPS_CMD_PROTOCOL_VERSION = 3`) or the **whole batch** is rejected and counted.

```java
public static native boolean worldCreateSharedArena(long world, int maxBodies, int maxColliders,
        int maxEvents, int maxCommands, long outAddress, long outSize);

MemorySegment outAddr = arena.allocate(8), outSize = arena.allocate(8);
if (!worldCreateSharedArena(world, 1024, 1024, 256, 64, outAddr.address(), outSize.address()))
    throw new IllegalStateException("arena: " + abiLastErrorCode());

long addr = outAddr.get(ValueLayout.JAVA_LONG, 0);     // the two out params are a u64 address / length
long size = outSize.get(ValueLayout.JAVA_LONG, 0);

// Read region offsets from the header (never recompute them from capacities):
//   12 flags, 44 cmd_write, 48 body_slot_stride, 56 cmd_slot_stride,
//   96 cmd_ring_offset, 124 cmd_rejected, body_slots start at 128
MemorySegment a = MemorySegment.ofAddress(addr).reinterpret(size);
a.set(ValueLayout.JAVA_INT, 12, 3 << 16);              // handshake: protocol v3

int  stride = a.get(ValueLayout.JAVA_INT, 56);         // command slot stride (64)
int  n      = a.get(ValueLayout.JAVA_INT, 44);         // written but not drained
long slot   = a.get(ValueLayout.JAVA_LONG, 96) + (long) n * stride;
a.set(ValueLayout.JAVA_INT, slot, 0);                  // 0 = AddForce
a.set(ValueLayout.JAVA_INT, slot + 4, bodyIndex);      // arena index, not a handle
a.set(ValueLayout.JAVA_DOUBLE, slot + 8, fx);
a.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
a.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
a.set(ValueLayout.JAVA_INT, 44, n + 1);                // commit

worldStep(world, 1.0 / 60.0);                          // drain -> step -> write back
int rejected = a.get(ValueLayout.JAVA_INT, 124);        // cumulative rejects; do not ignore
```

State is published through a generation seqlock (even = stable); position sits at `+8/+16/+24` inside the slot:

```java
long base = 128 + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
long g1, g2;
double x, y, z;
do {
    g1 = a.get(ValueLayout.JAVA_LONG, base);
    x  = a.get(ValueLayout.JAVA_DOUBLE, base + 8);
    y  = a.get(ValueLayout.JAVA_DOUBLE, base + 16);
    z  = a.get(ValueLayout.JAVA_DOUBLE, base + 24);
    g2 = a.get(ValueLayout.JAVA_LONG, base);
} while (g1 != g2 || (g1 & 1) != 0);
```

Command numbers: `0` AddForce, `2` SetVelocity, `3` SetPose (position + unit quaternion), `4` ApplyImpulse, `6` WakeUp, `12` AddForceAtPoint, `15` ApplyImpulseAtPoint. The numbering and layout are identical in the `mps-core` and `mps-cosmos` arenas, and a `mps-test` guard keeps them that way.

### 3. Space side: one orbit around Earth (C ABI / `cosmos.h`)

```c
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "cosmos.h"

int main(void) {
    /* dt = 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 Verlet substep, no n-body softening */
    struct CosmosWorld *w = cosmos_world_create(1.0, 8, 1, 2, 1, 0.0);
    if (!w) return 1;

    cosmos_world_set_central_body(w, 3);       /* 0 = Sun ... 3 = Earth ... 9 = Neptune; the central body sits at the world origin */
    cosmos_world_add_celestial(w, 3, 4);       /* Earth gravity field, spherical harmonics to degree 4 */

    /* 1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m */
    struct CosmosRigidBodyBuilder *b =
        cosmos_satellite_builder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0);
    uint64_t sat = cosmos_world_insert_body(w, b);   /* 0 = failure; builder ownership transfers */
    if (!sat) { cosmos_world_destroy(w); return 1; }

    for (int i = 0; i < 5827; ++i) {                 /* about one orbit (T ≈ 5827 s) */
        int32_t r = cosmos_world_step(w, 1.0);        /* 0 = fine; negative = this step was skipped */
        if (r != 0) { printf("step %d skipped (%d)\n", i, r); break; }
    }

    struct Vec3 p;
    if (cosmos_body_translation_out(w, sat, &p) == 1) {
        printf("satellite %.1f %.1f %.1f m, hill %.0f m\n",
               p.x, p.y, p.z, cosmos_hill_radius_for(w, sat, 7.0e6, 0.0));
    }

    const char *path = "/var/tmp/mission.mps";        /* must be absolute */
    uint32_t rc = cosmos_world_save(w, (const uint8_t *)path, (uint32_t)strlen(path));
    if (rc != 0) printf("save refused: %u\n", rc);    /* 1013 not absolute / 1015 not representable */

    cosmos_world_destroy(w);
    return 0;
}
```

The step return codes carry meaning: `0` success, `-3` dt ≤ 0, `-4` dt above the 10 s cap, `i32::MIN` the panic fallback sentinel (the error slot already holds `ERR_INTERNAL`). The Java names are the camel-case spelling of the same surface (`cosmosWorldCreate`, `cosmosWorldInsertBody`, `cosmosWorldStep`, `cosmosBodyTranslationOut`, ...).

### 4. Formulas only: offline maths in Rust (`mps-formula`)

The formula layer has no world, no Rapier and no handles, so it works as a plain numeric library; invalid input returns `None` / `Err` instead of a quiet `NaN`.

```rust
use mps_formula::celestial_data::EARTH_GM;
use mps_formula::spaceflight::{kepler_period, plane_change_delta_v};

let (r_leo, r_geo) = (6_778_137.0, 42_164_000.0);          // 400 km LEO / GEO, metres

let period = kepler_period(EARTH_GM, r_leo).expect("r > 0");
let v_leo = (EARTH_GM / r_leo).sqrt();
let dv_plane = plane_change_delta_v(v_leo, 28.5_f64.to_radians()).unwrap();

println!("LEO period {:.1} min, 28.5 deg plane change {:.0} m/s", period / 60.0, dv_plane);
```

The same formulas also export 163 `extern "C"` entry points, so a JVM can load `mps-ffm` alone and call them through FFM without the world API; their errors are read from the `mps-ffm` error slot.

### 5. Soft-body and particle pipelines: switches before bodies (Java)

```java
softPipelineSetPushPop(world, 1);
softPipelineSetStrainLimit(world, 1.05, 0.9, 4);       // limit / omega / iterations
softPipelineSetBudget(world, 200_000, 600_000);        // per-step particle / edge caps

long rope = softBodyBuildRope(world,
        0, 0, 5, 0, 0, 0,     // start / end
        8, 1.0, 1e-5, 4,      // particles / particle mass / compliance / iterations
        1, 1, 0, 1);          // pin_start / pin_end / closed / bending

worldStep(world, 1.0 / 60.0);
```

When one step's authoritative data exceeds the budget, that step runs with the passes off and counts the skip — step cost is capped by configuration rather than by the scene. The soft-body pipeline already has a JNI surface (the `softPipeline*` entries, with a real-JVM fixture under `crates/mps-test/java/soft-pipeline/`); the particle pipeline is C ABI only for now (`fluid_*` runs on it and gains the SoA cloud, SIMD kernels and parallel passes) and its JNI surface is still being laid down (see the unchecked items in `devlog/POA.md`).

### 6. Field notes (the things that bite)

- **`world_step` has no return value**: a rejected step is only visible in the error slot. `mps-core` requires `0 < dt ≤ 1 s`; `mps-cosmos` allows `0 < dt ≤ 10 s`.
- **The `cosmos` central body is assumed to sit at the world origin**: drag, solar radiation pressure and the post-Newtonian term all build on that; the Sun direction is supplied separately through `cosmos_world_set_sun_position`.
- **Handles do not cross worlds**: a handle is checked against a live table, so a handle minted by another world is refused instead of reading freed memory; the arena uses **indices**, not handles.
- **Quaternions**: an all-zero quaternion in `SetPose` is the "keep the current rotation" sentinel; a non-unit quaternion or a non-finite argument is rejected, never silently normalised.
- **Default features are empty**: `anvilkit-bridge` / `relative-force` / `gpu` symbols are absent from the default library, so code compiles and then fails at load — that is what the `headers` / `headers-cc` steps exist for.
- **Do not hand-edit generated files**: `include/*.h` and `crates/mps-web/src/metrics.rs` are regenerated and diffed by `verify`.
- **Archive paths must be absolute**, and an unreadable archive is refused explicitly instead of becoming a plausible-looking empty world.

## Build and acceptance

```powershell
git submodule update --init --recursive      # first clone: rapier is a submodule
cargo run -p xtask -- verify                  # the single gate, one exit code
cargo run -p xtask -- verify --list           # list the ten steps and their commands
cargo run -p xtask -- verify --keep-going --skip web-audit
```

| Step | What it does |
| --- | --- |
| `fmt` | rustfmt over the 10 workspace members only (**never `--all`**: the vendored fork has its own baseline) |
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
- Known gaps: the JNI surface for the particle pipeline, shard-parallel `world_step`, and whether the pose mirror becomes the default read path — see the unchecked items in `devlog/POA.md`.
