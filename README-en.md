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
| `mps-formula` | Pure formulas: numbers in, numbers out (classical mechanics, continua, optics, quantum, astrophysics, spaceflight, ...) | No Rapier, no handles, no arena, no physics world |
| `mps-arena` | The shared-memory arena protocol on its own: header, command ring, segmented layout, hole bookkeeping, command wire format | No physics, no Rapier, no handle types — a payload is described by an `ArenaSpec`, not by this crate |
| `mps-mode-abi` | The access-mode bundle contract: the descriptor an optional mode library publishes (magic, ABI version, mode id, name, contract version) and the status codes the host refuses one with | No behaviour, no dependency, no symbol of its own — a type-only contract |
| `mps-core` | General rigid-body world + the `mps_*` C ABI (soft bodies, particles, fluids, fracture, articulation, queries, events, shared-memory arena) | Never sends solver types across the ABI |
| `mps-cosmos` | Standalone space world + the `cosmos_*` C ABI (eight-level frames, celestial gravity, orbits, flight, domain/sector lattices) | Must not depend on `mps-core` |
| `mps-unsafe` | The metadata surface and the generated Java accessor for hosts that read the arenas through `sun.misc.Unsafe` (JDK 8 / Android; no FFM, no downcall) | No physics, no JNI, no arena of its own — it publishes offsets and one Java class pair |
| `mps-jni` | The cdylib a JVM loads (`[lib] name = "mps"`), exporting `Java_org_polaris2023_mps_*` | No physics logic |
| `mps-ffm` | ABI version probe + the formula-layer error channel | No JNI symbols |
| `mps-test` | Test mirror for the whole repo, one feature-gated folder per crate | Production crates carry no tests |
| `mps-web` | Dioxus SSR documentation site (zh-CN / en) | — |
| `mps-build-common` | The cbindgen invocation the three published headers share | — |
| `mps-bindgen-macro` | `#[java_struct]` / `#[java_enum]` markers that `gen-java` scans | Generates no runtime code |
| `xtask` | The acceptance gate and generators (`verify` / `dump-metrics` / `readme-metrics` / `gen-java` / `web-audit`) | — |

The loadable GPU stack: one type-only contract, one dispatcher and four device backends. None of
these is a dependency of the shipped libraries — they are built next to them and opened at run time
(`mps-core` → `mps-gpu` → a device backend), so a machine without a usable GPU still runs the whole
engine on the CPU.

| Crate | What it does | What it does not do |
| --- | --- | --- |
| `mps-gpu-abi` | The C contract of that stack: symbol names, the versioned structs, the device-symbol list | No device code, no dispatcher |
| `mps-gpu` | The dispatcher: the one library the host opens, forwarding to whichever backend exists | Does no device work itself |
| `mps-wgpu` | The wgpu backend (Vulkan / DX12 / Metal / GLES) | No rapier types, no f64 |
| `mps-cuda` | The CUDA backend (NVIDIA); links no CUDA runtime, it loads the driver | No rapier types, no f64 |
| `mps-cann` | The Ascend NPU backend through CANN / AscendCL | No rapier types, no f64 |
| `mps-opencl` | The OpenCL 1.2+ backend (legacy drivers, Kirin / Maleoon GPUs) | No rapier types, no f64 |

Dependencies are strictly one-way: `mps-formula` / `mps-mode-abi` / `mps-arena` ← `mps-core` / `mps-cosmos` ← `mps-jni` / `mps-ffm` / `mps-test` / `mps-web`. `mps-cosmos` must never depend on `mps-core`; the arena protocol belongs to neither, which is why it lives in `mps-arena`.

## Scale (current snapshot)

The numbers come from `cargo run -p xtask -- dump-metrics` (output: `crates/mps-web/src/metrics.rs`, never edited by hand) and move with the code; the table itself is synced in place by `cargo run -p xtask -- readme-metrics`:

<!-- metrics:begin -->
| Metric | Value |
| --- | --- |
| Workspace crates | 19 |
| Tests (`mps-test`, mirroring every crate) | 2854 |
| `mps-formula` submodules (disciplines + scientists) / public functions | 147 / 979 |
| `mps-core` C exports (`pub extern "C"`) | 1142 |
| `mps-cosmos` C exports (`cosmos_*`) | 156 |
| `mps-formula` C exports | 163 |
| JNI entries (`MPSNative` methods) | 940 |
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
## Working examples

These are written against the current headers and the current JNI surface; an ABI change has to move them too (the `headers-cc` step of `xtask verify` catches a header that disagrees first).

### 1. Smallest closed loop: drop a ball (Java / JNI)

JNI symbols are `Java_org_polaris2023_mps_MPSNative_<method>`, so the class declaring the natives must be exactly `org.polaris2023.mps.MPSNative` — a wrong package only shows up at run time as `UnsatisfiedLinkError`.

The declarations and the program therefore live in two files: `MPSNative.java` holds **declarations only** (the package line, the class and the `public static native` block; the class name must stay exactly `MPSNative`, or `Java_..._MPSNative_<method>` no longer resolves), and `MPSTest.java` holds the program, static-imports those declarations so unqualified calls still compile, and is the entry point `org.polaris2023.mps.MPSTest`. The nine JNI smoke fixtures under `crates/mps-test/java/<scenario>/` have exactly that shape.

```java
// MPSNative.java — declarations only: package line, class, natives.
package org.polaris2023.mps;

public final class MPSNative {
    private MPSNative() {}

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
}
```

```java
// MPSTest.java — the program; the static import keeps the unqualified calls compiling.
package org.polaris2023.mps;

import java.lang.foreign.Arena;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;

import static org.polaris2023.mps.MPSNative.*;

public final class MPSTest {
    private static final int DYNAMIC = 0;          // BodyStatus_Dynamic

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
cargo fetch --locked                                     # Populate the cache for offline metadata resolution
cargo build --release --locked -p mps-jni                 # artifact: [lib] name = "mps"
javac -d out MPSNative.java MPSTest.java                  # both files, same package and directory
java -cp out org.polaris2023.mps.MPSTest "$PWD/target/release/libmps.so"
```

`world_step` returns `void`: a rejected step has no return value, only the error slot (`abiLastErrorCode()`). That slot is thread-local and **per cdylib** — with both `mps-jni` and `mps-ffm` loaded, read it from the library that produced the error.

#### Copy-paste quickstart project

`crates/mps-test/java/quickstart/` is the same loop with no build scaffolding: `MPSNative.java` declares only the natives the example calls, and `Quickstart.java` creates a world, lays down the ground, drops a cube, steps it 60 times, reads y back, then destroys the world and checks that a second destroy is refused. No Maven or Gradle; run this from the repository root (replace `<mps.dll>` with the absolute path of the library on your machine — `libmps.so` / `libmps.dylib` on Linux / macOS):

```powershell
cargo fetch --locked
cargo build --locked -p mps-jni
javac -d out crates/mps-test/java/quickstart/org/polaris2023/mps/MPSNative.java crates/mps-test/java/quickstart/org/polaris2023/mps/Quickstart.java
java --enable-preview -cp out org.polaris2023.mps.Quickstart --native "<mps.dll>"
```

Output (the last digits vary with the build profile and the platform; this is what JDK 21 and JDK 17 both print):

```text
native library: <mps.dll>
mps ABI version: 5
cube y before stepping: 2.0000 m
cube y after 60 steps of 0.016667 s: 0.4998 m
second worldDestroy rejected with ERR_INVALID_ARGUMENT (2)
quickstart ok
```

The pose read goes through `rigidBodyGetTranslation`, which answers a fresh `double[3]`, so the example needs neither a native buffer nor `java.lang.foreign`; a host that reads poses every frame should use the out-parameter entry `rigidBodyGetTranslationOut` or the shared-memory arena instead and skip the per-call allocation. The second `worldDestroy` reports `ERR_INVALID_ARGUMENT (2)`: the JNI layer refuses the destroyed handle before the C entry runs, and a raw C host passing the dead pointer reaches the same code through the registry check.

Cosmos handle registries check that a world or builder address is live, but do not pin its allocation. The host must externally serialize every operation on a given world (including reads and destruction) and every use, insertion/consumption, and destruction of a given builder; concurrent access to the same handle, especially a call racing with destruction, is unsupported and can cause undefined behavior. Version checks are separate too: `COSMOS_ABI_VERSION` covers the C symbols/constants/struct surface, `COSMOS_ARENA_VERSION` covers the shared-memory arena layout, and `WORLD_ARCHIVE_VERSION` / `DOMAIN_ARCHIVE_VERSION` cover their archive schemas; matching one does not establish compatibility for the others.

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
//   96 cmd_ring_offset, 124 cmd_rejected, 152 body_slots base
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
long base = a.get(ValueLayout.JAVA_LONG, 152) + (long) bodyIndex * a.get(ValueLayout.JAVA_INT, 48);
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

The body-slot base is published at offset `152` (`u64`, `176` for `mps-core`) so a host never hardcodes a header size — a legacy 128-byte-header arena (the cosmos one) publishes no such word, and for it the field is absent and the base is `128`.

A body slot is **144 bytes** (layout version 6): after `user_data` at `+88` the orientation quaternion is **appended** at `+96..+128` (`x, y, z, w`, four `f64`s), and after the rotation a **flags** word is appended at `+128` (`u32`) followed by 12 reserved bytes that are always zero. Not one existing field moved in either step. So the loop above reads one slot per body per frame and gets the position, both velocities, the angular velocity, the orientation and the change bit together — still with no FFI call:

```java
double qx = a.get(ValueLayout.JAVA_DOUBLE, base + 96);
double qy = a.get(ValueLayout.JAVA_DOUBLE, base + 104);
double qz = a.get(ValueLayout.JAVA_DOUBLE, base + 112);
double qw = a.get(ValueLayout.JAVA_DOUBLE, base + 120);
int  flags      = a.get(ValueLayout.JAVA_INT, base + 128);   // bit0 = changed
boolean changed = (flags & BODY_SLOT_FLAG_CHANGED) != 0;
```

The per-body fields a host needs only occasionally (mass, inverse mass, linear/angular damping, gravity scale, locked-axes bits, the CCD and enabled flags) do not live in that hot slot: they sit in a separate **cold region**, one 64-byte record per body, laid out last of all (after the joint region). Its base is published in the header's `body_cold_slots` (offset `160`, `u64`) and its record stride in `body_cold_slot_stride` (offset `168`, `u32`, `64` for `mps-core`). A per-frame loop therefore touches 144 bytes per body, and a cold field costs a second lookup only when a host actually wants it:

```java
long coldBase   = a.get(ValueLayout.JAVA_LONG, 160);   // 0 = this arena has no cold region
int  coldStride = a.get(ValueLayout.JAVA_INT, 168);
long cold       = coldBase + (long) bodyIndex * coldStride;
// cold + 0  generation(u64)  +8  handle(u64)      +16 mass            +24 inv_mass
//      +32 linear_damping     +40 angular_damping  +48 gravity_scale  +56 locked_axes(u32)
//      +60 flags(u32: bit0 ccd_enabled, bit1 enabled, bit2 changed)
```

### 2a. Per-body change detection: "did this body's payload change since the last frame?"

`flags` bit0 (`BODY_SLOT_FLAG_CHANGED`, value `1`) says whether the payload this frame publishes differs from the one the **previous published frame** carried: set when any payload byte differs, cleared when the payload is byte-for-byte identical. Bits 1..31 are reserved and published as zero, and the 12 bytes behind the word are zero too.

How it is computed, and why it costs no memory: the arena holds **one** region, so the bytes sitting in a slot *are* the payload the previous frame published. The writer therefore (1) reads the slot's current payload back into a small stack buffer, (2) compares it with the payload it is about to write, and (3) takes the seqlock (generation to odd), writes the payload plus the computed bit, and releases it. The bit is always published inside the same generation window as the payload it describes, so a host that reads it between its two generation reads sees a pair that belongs together.

The exact semantics, because the natural reading is the wrong one: the bit means "differs from the frame published before the one I am reading". **A host must not interpret bit0 as "the body moved", or as "changed at all".** The comparison covers every payload byte, so a body that moved and came back to the same bits reads `0`, and a body whose `user_data`, `body_type` or sleeping word changed reads `1` without moving. A body reports `0` for as long as its payload repeats, which is what makes the bit useful.

The host-side benefit is the whole point: a renderer, a physics debug view or a GPU uploader can **skip the upload of every body whose bit is `0`**, because the bytes it already holds are exactly the bytes in the slot — no re-upload, no diffing on the host side, no extra copy in the arena.

The body cold record carries the same answer in the flags word it already had, as bit2 (`BODY_COLD_FLAG_CHANGED`, value `4`; bit0 is `ccd_enabled`, bit1 `enabled`). It needs no new field and no new bytes, and it is computed the same way against the cold record's own bytes. Because the comparison excludes the flags word itself, flipping `ccd_enabled` or `enabled` alone does **not** set it — compare those two bits yourself when they matter.

A collider slot now carries the same bit too (layout version 7): a collider record is **96 bytes**, every one of its previous 80 bytes keeps its offset, a `flags` word is **appended** at `+80` (bit0 = `COLLIDER_SLOT_FLAG_CHANGED`), and the twelve bytes behind it are reserved and always zero. Read the slot stride out of the header (offset `52`) instead of hardcoding 80. The joint record did not grow — it stays 128 bytes: it already had a flags word, and version 7 added bit2 (`JOINT_FLAG_CHANGED`) to it, with exactly the meaning of the body slot's bit0.

The three changed bits — bit0 of a body slot, bit0 of a collider slot and bit2 of a joint record (the cold record's bit2 is the same rule) — share one definition: **differs from the frame published immediately before the one you are reading** — never "changed at all", never "moved".

Read the slot stride and the cold stride out of the header every time (offsets `48` / `168`) instead of hardcoding them: layout version 5 widened the body slot from 96 to 128 and the header from 160 to 176, layout version 6 widened the body slot again from 128 to 144 (the flags word), and an old literal silently reads the wrong bytes.

The **cosmos** arena publishes the same two words since its layout version 5, at its own offsets: the cross-slot frame generation at header offset `112` and the body slot's changed bit at slot offset `152` (bit0 of the slot `flags` word, `MPS_COSMOS_BODY_SLOT_FLAG_CHANGED`). Read it there through the constants the header exports rather than through `mps-core`'s numbers - the two flavours keep the same discipline and the same meaning, not the same offsets. The generation is odd while a flush is publishing and even when the arena is stable, so a host reads it **before** and **after** its slot reads and re-reads if it is odd or changed; the changed bit says whether the body's payload differs from the frame published immediately before the one being read, so a renderer can skip uploading a body whose bit is `0`.
Command numbers: `0` AddForce, `2` SetVelocity, `3` SetPose (position + unit quaternion), `4` ApplyImpulse, `6` WakeUp, `12` AddForceAtPoint, `15` ApplyImpulseAtPoint. The numbering and layout are identical in the `mps-core` and `mps-cosmos` arenas, and a `mps-test` guard keeps them that way.

### 2b. Arenas larger than one mapping (segmented arenas)

A `java.nio.ByteBuffer` indexes with an `int`, so one mapping can never exceed 2 GiB — that is a JDK property, not an engine limit. An arena that needs more is **one logical arena split into 1 GiB segments**, each mapped separately. The layout does not move: header offsets, slot strides and the command protocol are unchanged, and while the arena fits in one segment `worldGetArenaDirectByteBuffer` is still the whole thing.

```java
public static native long worldGetArenaSegmentCount(long world);
public static native long worldGetArenaSegmentAddress(long world, int index);
public static native long worldGetArenaSegmentSize(long world, int index);          // <= MPS_CORE_ARENA_SEGMENT_BYTES
public static native long worldGetArenaSegmentLogicalStart(long world, int index);
public static native long worldGetArenaSegmentBodyBase(long world, int index);      // first body slot in it
public static native long worldGetArenaSegmentBodyCapacity(long world, int index);
public static native long worldGetArenaSegmentHandleBase(long world, int index);
public static native long worldGetArenaSegmentHandleCapacity(long world, int index);

long count = worldGetArenaSegmentCount(world);
MemorySegment[] segments = new MemorySegment[(int) count];
long[] logicalStart = new long[(int) count];
for (int i = 0; i < count; i++) {
    segments[i] = MemorySegment.ofAddress(worldGetArenaSegmentAddress(world, i))
            .reinterpret(worldGetArenaSegmentSize(world, i));
    logicalStart[i] = worldGetArenaSegmentLogicalStart(world, i);   // where it sits in the layout
}
```

Every access unit stays wholly inside one segment: cut points land on region boundaries or on a whole multiple of the region's stride, so a body slot, a command slot, a collider slot, an event slot or a handle-map entry is never split across two mappings. `worldGetArenaSegmentBodyBase` / `..._BodyCapacity` hand a host each segment's body range directly, so it never has to replay that arithmetic. Header `flags` bit 0 (`MPS_CORE_ARENA_FLAG_SEGMENTED`) marks a multi-mapping arena, `MPS_CORE_ARENA_SEGMENT_BYTES` (1 GiB) and `MPS_CORE_ARENA_MAX_SEGMENTS` (1024) bound it, the capacity caps are 1e8 slots per array, and `MPS_CORE_MAX_ARENA_TOTAL_BYTES` is now a 1 TiB total instead of a 256 MiB ceiling. The cosmos arena mirrors all of it (`cosmos_world_get_shared_arena_segment_*` / `cosmosWorldGetSharedArenaSegment*`).

### 2c. Which access mode is installed? (the optional bundle libraries)

The bundle is two layers, not one sentence about "no build-time trade-off":

1. **Run-time negotiation and refusal** (the layer that was always there): a deployment ships `mps` plus, optionally, one or two **mode libraries** next to it, and the host asks them at run time — the same shape the GPU stack uses;
2. **Build-time removal**: `mps-core`'s `arena` feature (**on by default**, so every existing build is unchanged) decides whether the host library contains the arena implementation at all. A host built with `--no-default-features` carries no publisher, no command ring, no segment machinery and no slot writers; the fifteen `world_*arena*` symbols stay and refuse exactly as documented.

This is measured, not asserted (this repository, Windows, release + `strip` + thin LTO): `cargo build -p mps-jni --release` = **9,242,624 bytes**, `cargo build -p mps-jni --release --no-default-features` = **9,191,936 bytes**, a difference of **50,688 bytes (about 0.55 %)**; the dev profile goes from 17,486,848 to 17,419,776, a difference of 67,072 bytes. What goes away is not the whole `mps-arena` crate: that one is the *protocol* two arenas share, and `mps-cosmos` has an arena of its own, so it stays in the library. What goes away is `mps-core`'s own copy of the implementation (`SharedPhysicsArena`: the command drain, the body/collider/joint slot writers, the force report, the integration parameters, the segment planner).

| Shipped next to the host | What the host may do |
| --- | --- |
| `mps` alone | Classic FFI read-back: one JNI call per value. Complete, works everywhere |
| `mps` + `mps-arena` | **Arena mode**: map one buffer per world and read whole frames out of it |
| `mps` (`--no-default-features`) + `mps-arena` | **Still classic FFI read-back only**: the library is there but the host was not built with the arena, so it refuses with `ERR_UNSUPPORTED` instead of pretending |
| `mps` + `mps-unsafe` | **Unsafe mode**: the same arena through `sun.misc.Unsafe` (no `java.lang.foreign`) |
**Who actually writes the slots.** The library is not only a descriptor and a refusal any more: `mps-arena` exports `mps_arena_publish_frame_v1`, which publishes a whole frame - the seqlock window per slot, the changed bit, the body count and the frame generation - from a stream of plain records the host hands it through a callback table. The library never sees a `PhysicsWorld`; the host keeps ownership of the world and only converts its rigid bodies into those records. That is what makes "strip the publisher out of the host and put it in the library" a packaging choice rather than a rewrite. Two things bound the claim: the contract covers the **hot body slots and the body count**, not the collider, joint, cold-record, event-ring, force-report or handle-map regions, which the host still publishes itself; and a delegated step opens two publication windows instead of one (`PUBLICATION_WINDOWS_PER_STEP`), so a reader that wants both regions has to read across both. The two paths are pinned to produce byte-identical body slots by a test, which is what makes the delegation a fact rather than a claim.
| `mps` + both | Both modes; they are additive, not alternatives |

A stripped build must give a **clear refusal**, not a fake success. Inside a host library without the arena:

| Call | Answer |
| --- | --- |
| `worldCreateSharedArena` | `false`, `lastErrorCode() = ERR_UNSUPPORTED` (5), both out-parameters untouched |
| `worldDestroySharedArena` / `worldResetSharedArenaEvents` | `void`, does nothing, `lastErrorCode() = ERR_UNSUPPORTED` |
| `worldGetSharedArenaAddress` / `...Size` / `...SegmentAddress` / `...SegmentSize` / `...SegmentLogicalStart` | `0` |
| `worldGetSharedArenaDropped` / `...RejectedCommands` / `...SegmentCount` / `...SegmentBodyCapacity` / `...SegmentHandleCapacity` | `0` |
| `worldGetSharedArenaSegmentBodyBase` / `...HandleBase` | `0` (not `u32::MAX`, which stays reserved for "this segment holds no body slot") |

"Address 0 and segment count 0" is still the ordinary case a host has to handle (that is every host that has not created an arena yet), so **what tells "no arena" apart from "no arena compiled in" is `lastErrorCode()` and the return value of `worldCreateSharedArena`**. A host that wants to know earlier can ask the FFM probe library: `abi_supports_arena()` is this build fact (1 for a default build, 0 for a stripped one).

The same change fixes the mode probe: **available = compiled in AND library present**. "The library is present" used to be the whole answer, so a stripped host with `mps_arena.dll` next to it advertised a mode it cannot serve. That combination now leaves the bit clear in `modesEnabled()`, `modeAvailable()` answers `false`, and the report carries a per-mode `compiled` flag plus a `RESOLUTION_NOT_COMPILED` (7) that is distinct from "no library found" — "the file is there, this host was not built with it". The probe does not even `dlopen` the file in that case: it already knows the answer, and running a foreign library's initialisers to change nothing is not free.

```java
public static native int modesEnabled();          // bitmask: 1 << modeId, 0 = classic FFI only
public static native boolean modeAvailable(int mode);
public static native int modeContractVersion(int mode);   // 0 when the mode is unavailable

int ARENA  = 1;
int UNSAFE = 2;

int modes = modesEnabled();
if ((modes & (1 << ARENA)) != 0 && modeContractVersion(ARENA) == 1) {
    // Drive the shared-memory arena: one call per frame, all values from the buffer.
} else if ((modes & (1 << UNSAFE)) != 0) {
    // Same arena, read through sun.misc.Unsafe (JDK 8 / Android).
} else {
    // Classic FFI read-back. Always correct, and slowest.
}
```

What the probe does, in order: look for `mps-arena.dll` / `mps_arena.dll` (and the `mps-unsafe` pair) in **the directory of the host library itself** (`GetModuleHandleExW` on Windows, `dladdr` on unix — not `current_exe()`, which is the JVM), then in every directory listed in `MPS_MODE_PATH`, and nowhere else. It never passes a bare file name to the loader, because a bare name follows the OS search path and can pair the host with a different build of the engine. A library is accepted only if it exports its own mode's descriptor symbol (`mps_arena_mode_descriptor_v1` for the arena library, `mps_unsafe_mode_descriptor_v1` for the Unsafe one — two names, so both libraries can be linked into one binary) and that descriptor passes the version/mode/name check (`mps-mode-abi`); anything else is refused and reported, not guessed. A missing file is not an error: it means the deployment took the classic path, and `lastErrorCode()` stays untouched.

Loading a mode library is additive to a running process: the descriptor's contract version is what a host compares before it trusts a symbol beyond it, and the host keeps the library loaded for the life of the process, so a pointer it handed out can never outlive its code. `mps-mode-abi` documents the wire layout, the status codes and the bundle model itself.

### 3. Space side: one orbit around Earth (Java / JNI)

```java
public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosWorldStep(long world, double dt);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosWorldSave(long world, byte[] path);
public static native void cosmosWorldDestroy(long world);

// dt = 1 s, 8 solver iterations, 1 CCD substep, 2 = Yoshida4, 1 Verlet substep, no n-body softening
long world = cosmosWorldCreate(1.0, 8, 1, 2, 1, 0.0);
if (world == 0) throw new IllegalStateException("cosmos world: " + abiLastErrorCode());

cosmosWorldSetCentralBody(world, 3);       // 0 = Sun ... 3 = Earth ... 9 = Neptune; the central body sits at the origin
cosmosWorldAddCelestial(world, 3, 4);      // Earth gravity field, spherical harmonics to degree 4

// 1 t in a 7,000 km circular orbit (~7.546 km/s), radius 1 m
long satellite = cosmosWorldInsertBody(world,
        cosmosSatelliteBuilder(1000.0, 7.0e6, 0.0, 0.0, 0.0, 7.546e3, 0.0, 1.0));
if (satellite < 0) throw new IllegalStateException("insert: " + abiLastErrorCode());

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    for (int i = 0; i < 5827; i++) {                  // about one orbit (T ~ 5827 s)
        int r = cosmosWorldStep(world, 1.0);           // >0 = advanced milliseconds (1 s -> 1000); <0 = skipped
        if (r < 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
    }
    cosmosBodyTranslationOut(world, satellite, p.address());
    System.out.printf("satellite %.1f %.1f %.1f m%n",
            p.get(ValueLayout.JAVA_DOUBLE, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16));
}

byte[] path = "/var/tmp/mission.mps".getBytes(java.nio.charset.StandardCharsets.UTF_8);  // must be absolute
int rc = cosmosWorldSave(world, path);              // 1013 not absolute / 1015 not representable
if (rc != 0) System.out.println("save refused: " + rc);

cosmosWorldDestroy(world);
```

The step return codes carry meaning, and **success is not 0**: a positive value is the **milliseconds actually advanced** (`dt = 1 s` gives `1000`, `dt = 10 s` gives `10000`), `-1` means the step was split into substeps, `-2` dt not finite, `-3` dt <= 0, `-4` dt above the hard 10 s cap, and `i32::MIN` is the panic fallback sentinel (the error slot already holds `ERR_INTERNAL`). So test `r < 0`, never `r != 0`.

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

### 5. Pipelines: switches before bodies (Java)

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

When one step's authoritative data exceeds the budget, that step runs with the passes off and counts the skip — step cost is capped by configuration rather than by the scene. Both pipelines now have a complete JNI surface (`softPipeline*`, `fluid*` / `particlePipeline*`); the worked project below is built on it.
### 6. Queries: cast down to find the ground (and exclude yourself)

`RayHit` is a 48-byte `repr(C)` record: `collider@0` (u64), `time_of_impact@8` (f64), `normal@16` (3 x f64), `feature@40` (u32). The filter you need most often is "exclude the body this ray starts inside", or the first hit is yourself.

```java
public static native long queryCastRay(long world, double ox, double oy, double oz,
        double dx, double dy, double dz, double max_toi, int solid,
        int flags, int memberships, int filter, int use_groups,
        long exclude_collider, int use_exclude_collider,
        long exclude_rigid_body, int use_exclude_rigid_body, long out_hit);

MemorySegment hit = arena.allocate(48);                 // RayHit
long collider = queryCastRay(world,
        0, 2, 0,  0, -1, 0, 100,                        // from (0,2,0) 100 m straight down
        1,                                              // solid = 1
        0, 0, 0, 0,                                     // flags = 0, groups ignored
        0, 0,                                           // no collider exclusion
        myBody, 1,                                      // exclude my own rigid body
        hit.address());

if (collider > 0) {
    double toi = hit.get(ValueLayout.JAVA_DOUBLE, 8);   // distance to impact (m)
    System.out.printf("ground at y = %.3f, collider %d%n", 2 - toi, collider);
}
```

`flags` is rapier's `QueryFilterFlags` bit set (exclude fixed / kinematic / dynamic bodies, sensors, ...); `memberships`/`filter` are the collision groups and are ignored while `use_groups` is 0. The same filter arguments work on `queryCastRay`, `queryCastShape`, `queryProjectPoint` and the `queryIntersect*` family.

### 7. Characters: a third-person controllable body (auto-step, ground snap, slope limits)

A character body is the third body type and it is addressed by **dense id, not a handle**: the `long` returned by `characterBodyCreate` *is* that id, and every later call takes an `int id`.

```java
long id = characterBodyCreate(world,
        2 /* CapsuleY */, 0.9 /* half_height */, 0.35 /* radius */, 0, 0,
        0, 1, 0);                                        // spawn point
int cid = (int) id;

characterBodySetAutostep(world, cid, 1, 0.35, 0.2, 0);            // 0.35 m steps
characterBodySetSnapToGround(world, cid, 1, 0.5);                 // no floating downhill
characterBodySetSlopeAngles(world, cid, Math.toRadians(50), Math.toRadians(40)); // climb / slide
characterBodySetSlide(world, cid, 1);

MemorySegment mv = arena.allocate(32);               // EffectiveCharacterMovement
boolean grounded = characterBodyMove(world, cid, dx, dy, dz, dt, mv.address());
if (grounded && jumpPressed) characterBodyMove(world, cid, 0, 0.45, 0, dt, mv.address());
```

The return value of `characterBodyMove` *is* "grounded right now"; the out record carries the movement actually applied and whether the body is sliding down a slope. Character motion does not go through the solver: when it has to push other bodies, call `characterBodySolveImpulses(world, cid, dt, characterMass)` afterwards.

### 8. Vehicles: ray-cast car (4 wheels, suspension, engine)

```java
long car = vehicleControllerCreate(world,
        1 /* Cuboid */, 1.0, 0.3, 2.0, 0,                // chassis half-extents
        0, 20, 0);                                       // spawn point
int vid = (int) car;

for (double x : new double[] {-0.9, 0.9})
    for (double z : new double[] {-1.5, 1.5})
        vehicleControllerAddWheel(world, vid,
                x, 0, z,          // suspension anchor in chassis space
                0, -1, 0,         // suspension direction (down)
                0, 0, -1,         // axle direction
                0.3,              // suspension rest length
                0.4,              // wheel radius
                24.0, 0.8, 0.8,   // stiffness / compression damping / relaxation damping
                1.5,              // side friction slip
                0.3,              // max suspension travel
                6000.0,           // max suspension force
                0.5);             // side friction stiffness

vehicleControllerSetEngineForce(world, vid, 0, 1200);  // per wheel
vehicleControllerSetSteering(world, vid, 0, Math.toRadians(6));
vehicleControllerUpdate(world, vid, dt);               // inject suspension/tyre forces
worldStep(world, dt);
```

`vehicleControllerUpdate` only injects forces; integration is still `worldStep`. It is a **ray-cast** vehicle: the wheels cast rays down to find ground, so it needs real gravity (not `gravity_scale = 0`) and real terrain colliders — in mid-air it falls back to the static-load tyre model.

### 9. Trigger zones: a one-shot "player entered the room"

```java
long zone = sensorZoneCreate(world,
        1 /* Cuboid */, 1.5, 1.0, 0.2, 0,                // a door-shaped volume
        0, 1, 0);
int zid = (int) zone;

sensorZoneSetEdge(world, zid, 1);        // fire only on the rising edge

// each frame
worldStep(world, dt);
if (sensorZonePoll(world, zid) && sensorZoneIsTriggered(world, zid)) {
    int n = sensorZoneContactCount(world, zid);
    sensorZoneGetContacts(world, zid, contacts.address(), n);   // array of ColliderHandleRaw
    sensorZoneConsume(world, zid);       // consume it so it cannot fire twice
}
```

Edge mode plus `consume` is the only reliable one-shot pattern: without the consume, the same entry stays visible to later polls.

### 10. Fracture: Voronoi pre-cut pieces + contact-force auto-break

```java
// A fracturable body: one cuboid cut by Voronoi seeds
MemorySegment seeds = arena.allocate(24L * seedCount);            // array of Vec3
MemorySegment material = arena.allocate(40);                      // FractureMaterial
material.set(ValueLayout.JAVA_DOUBLE, 0, 50e9);                   // youngs_modulus
material.set(ValueLayout.JAVA_DOUBLE, 8, 0.25);                   // poisson_ratio
material.set(ValueLayout.JAVA_DOUBLE, 16, 1.2e6);                 // fracture_toughness
material.set(ValueLayout.JAVA_DOUBLE, 24, 120.0);                 // surface_energy
material.set(ValueLayout.JAVA_DOUBLE, 32, 2500.0);                // density

long glass = fractureMeshBodyCreateWithVoronoi(world,
        1 /* Cuboid */, 0.5, 1.0, 0.02, 0, 0, 5, 0,                 // a pane of glass
        -0.5, -1.0, -0.02, 0.5, 1.0, 0.02,                          // fracture bounds
        seeds.address(), seedCount,
        material.address(),
        1 /* connect_fragments */, 0.0 /* edge_shrink */);

fractureMeshBodySetTrigger(world, (int) glass, 1 /* stress intensity */, 1.0e6);

// after each step: whatever got hit hard enough breaks itself, returns the ids
int broken = worldAutoFractureFromContactForces(world, 1.0, idsBuffer.address(), 64);
```

Trigger modes: `0` manual (`fractureMeshBodyTrigger`), `1` stress intensity, `2` Griffith energy criterion, `3` fatigue (accumulated damage reaches 1.0). Auto-break reads the contact-force queue, which is single-consumer: reading it clears it.

### 11. Voxel terrain: a `byte[]` chunk becomes a static collider

```java
byte[] chunk = new byte[16 * 16 * 16];     // 0 = empty, non-zero = solid
long cb = colliderBuilderCreateVoxelBytes(chunk,
        16, 16, 16,                        // grid size on each axis
        0.5, 0.5, 0.5,                     // cell size (m)
        ox, oy, oz,                        // chunk origin
        0 /* mode */, 0 /* dynamic_body */, 0, 0);
long ground = worldInsertCollider(world, colliderBuilderBuild(cb));   // static: no parent body
```

The `byte[]` is length-checked against `size_x * size_y * size_z`: a short array is rejected (`ERR_INVALID_ARGUMENT`) instead of being walked past its end. To dig a soft body into voxels use `softBodyVoxelDig`; the granular/voxel link is `softGranularLinkVoxelDig`.

### 12. Event streams: collisions and contact forces (batched ring drain)

```java
worldInitCollisionEventRing(world, 4096);
worldInitContactForceEventRing(world, 1024);

// each frame
worldStep(world, dt);

MemorySegment ev = arena.allocate(32L * 256);                     // CollisionEventRecord = 32 B
int n = worldDrainCollisionEventRing(world, ev.address(), 256);
for (int i = 0; i < n; i++) {
    long base = i * 32L;
    boolean started = ev.get(ValueLayout.JAVA_BYTE, base) != 0;    // started / stopped
    long c1 = ev.get(ValueLayout.JAVA_LONG, base + 8);
    long c2 = ev.get(ValueLayout.JAVA_LONG, base + 16);
    boolean sensor = ev.get(ValueLayout.JAVA_BYTE, base + 24) != 0;
}
```

`CollisionEventRecord` is 32 bytes: `started@0` (u8), `collider1@8`, `collider2@16`, `sensor@24`, `removed@25`. A contact-force record is 80 bytes and, besides the two colliders, carries the total force, its magnitude, the direction and magnitude of the peak force — that is the one to use for "did this hit hard enough to break something". Set the threshold with `colliderBuilderSetContactForceEventThreshold` first so you do not shovel every contact into the JVM.

### 13. Recording and replay: capture, export, cold start

```java
debugRecordingStart(world, 600);       // ring buffer; the oldest frame is dropped when full
// after each step:
debugRecordingCapture(world);          // no-op when not recording, so call it unconditionally
debugRecordingStop(world);             // returns the number of retained frames

MemorySegment blob = arena.allocate(8L * blobSlotsF64);
int written = debugRecordingExport(world, blob.address(), blobSlotsF64);
// the first two slots are [frame_count, f64_per_frame_max]; each frame starts with the MPSDR01 magic
```

`cosmos_world_save` / `cosmos_world_load` are the other route, and their semantics are "**become that world**", not merge: loading clears the existing frame graph, bodies and gravity sources, so handles never mix with the old world. On the `mps-core` side there are only in-memory snapshots (`world_body_snapshot` / `world_dynamic_body_snapshot`) plus the recording; file archives live in `mps-cosmos`. Recording is for deterministic reproduction, archiving for levels and mission saves.

### 14. Field notes (the things that bite)

- **`world_step` has no return value**: a rejected step is only visible in the error slot. `mps-core` requires `0 < dt <= 1 s`; `mps-cosmos` allows `0 < dt <= 10 s`, and `cosmosWorldStep` returns the **advanced milliseconds** on success (not 0) with negatives for failures.
- **The `cosmos` central body is assumed to sit at the world origin**: drag, solar radiation pressure and the post-Newtonian term all build on that; the Sun direction is supplied separately through `cosmos_world_set_sun_position`.
- **Handles do not cross worlds**: a handle is checked against a live table, so a handle minted by another world is refused instead of reading freed memory; the arena uses **indices**, not handles.
- **Two id spaces — do not mix them**: rigid bodies and colliders use handles (u64); character bodies, vehicles, trigger zones, fracture bodies, soft bodies and fluids use dense ids (int). Passing a handle where an id is expected only yields `ERR_NOT_FOUND`.
- **`shape_type` is an integer code**: `0` Ball(a = radius), `1` Cuboid(a,b,c = half-extents), `2` CapsuleY(a = half-height, b = radius), `3/4` CapsuleX/Z, `5` Cylinder, `6` RoundCylinder, `7` Cone, `8` RoundCone, `9` RoundCuboid (the fourth argument is the border radius).
- **Quaternions**: an all-zero quaternion in `SetPose` is the "keep the current rotation" sentinel; a non-unit quaternion or a non-finite argument is rejected, never silently normalised.
- **Event rings must be initialised first**: draining without `worldInit*EventRing` returns 0 events, and that is not an error.
- **Default features are not empty**: the host libraries enable `arena` by default, while the optional bridge features and `mps-core`'s `profiler` stay off. `anvilkit-bridge` / `relative-force` symbols are absent from the default library, so code compiles and then fails at load — that is what the `headers` / `headers-cc` steps exist for. `--no-default-features` keeps the published arena entries but makes their calls report `ERR_UNSUPPORTED` explicitly.
- **Do not hand-edit generated files**: `include/*.h` and `crates/mps-web/src/metrics.rs` are regenerated and diffed by `verify`.
- **Archive paths must be absolute**, and an unreadable archive is refused explicitly instead of becoming a plausible-looking empty world.
## Tutorial: eight solar-system simulations (Java)

Eight teaching demos built on `mps-cosmos`: **demo one** puts the eight planets into a
heliocentric world and runs one day, **demo two** builds the Earth-Moon system and uses the
Hill radius to explain why the Moon is stable while a satellite is not, and **demos three and
four** are a binary and a hierarchical triple star system, each with a slingshot (gravity
assist), **demo five** derives a whole asteroid belt from one 112-byte description, **demo six**
chains two assists in one pass, **demo seven** previews a ring of N stars, and **demo eight** is
Hou Yi shooting nine of ten suns and letting the planet re-evolve. The first seven use the same
handful of calls: set the central body, register gravity sources or n-body
masses, insert bodies, advance 10 s at a time, read positions and velocities back.

The natives both demos share (the declaring class must be exactly `org.polaris2023.mps.MPSNative`):

```java
public static native long cosmosWorldCreate(double dt, int solverIterations, int ccdSubsteps,
        int orbitIntegration, int verletSubsteps, double nBodySofteningSq);
public static native void cosmosWorldDestroy(long world);
public static native int cosmosWorldStep(long world, double dt);
public static native boolean cosmosWorldSetCentralBody(long world, int celestialId);
public static native int cosmosWorldAddCelestial(long world, int celestialId, int maxShDegree);
public static native int cosmosWorldAddMoon(long world, int moonIndex);
public static native long cosmosSatelliteBuilder(double mass, double px, double py, double pz,
        double vx, double vy, double vz, double radius);
public static native long cosmosWorldInsertBody(long world, long builder);
public static native int cosmosBodyTranslationOut(long world, long body, long outTranslation);
public static native int cosmosBodyLinvelOut(long world, long body, long outVelocity);
public static native boolean cosmosWorldAddNBody(long world, long body, double mass);
public static native double cosmosHillRadiusFor(long world, long body, double semiMajorAxis, double eccentricity);
public static native int abiLastErrorCode();
```

### Demo one: eight planets, one day per run

Four things this lesson teaches:

1. **The central body sits at the origin**: `cosmosWorldSetCentralBody(world, 0)` puts the Sun
   there and `cosmosWorldAddCelestial(world, 0, 0)` registers its gravity field (harmonic
   degree 0 = GM only). The planets orbit the origin, so heliocentric distances cost no f64
   precision.
2. **Insert from perihelion conditions**: given a semi-major axis `a` and eccentricity `e`,
   the perihelion distance is `r_p = a(1-e)` and vis-viva gives the perihelion speed
   `v_p = sqrt(GM(1+e)/r_p)` — the cheapest way to turn real orbital data into an initial state.
3. **One step is at most 10 s**: the hard cap is 10 s, so "a day" is 8640 calls. To move the loop
   to the native side use `cosmosWorldStepN(world, 10.0, 8640)`, but note its different convention:
   **0 = success, 1/2/3 = not finite / <= 0 / over the cap**.
4. **Success returns milliseconds**: `cosmosWorldStep` returns `10000` for a 10 s step, not 0;
   only `< 0` means the step was skipped.

```java
final double GM_SUN = 1.32712440018e20;          // m^3/s^2
double[][] planets = {                            // a (m), e, mass (kg), radius (m)
    {5.7909e10, 0.2056, 3.301e23, 2.44e6},        // Mercury
    {1.08209e11, 0.0068, 4.867e24, 6.05e6},       // Venus
    {1.49598e11, 0.0167, 5.972e24, 6.37e6},       // Earth
    {2.27939e11, 0.0934, 6.417e23, 3.39e6},       // Mars
    {7.7857e11, 0.0489, 1.898e27, 7.00e7},        // Jupiter
    {1.43353e12, 0.0565, 5.683e26, 5.82e7},       // Saturn
    {2.87246e12, 0.0457, 8.681e25, 2.54e7},       // Uranus
    {4.49506e12, 0.0113, 1.024e26, 2.46e7},       // Neptune
};

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
cosmosWorldSetCentralBody(world, 0);
cosmosWorldAddCelestial(world, 0, 0);

long[] bodies = new long[planets.length];
for (int i = 0; i < planets.length; i++) {
    double a = planets[i][0], e = planets[i][1];
    double rp = a * (1.0 - e);                      // perihelion distance
    double vp = Math.sqrt(GM_SUN * (1.0 + e) / rp); // perihelion speed
    bodies[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
            planets[i][2], rp, 0, 0, 0, vp, 0, planets[i][3]));
}

long advancedMs = 0;
for (int s = 0; s < 8640; s++) {                    // one day = 86400 s / 10 s
    int r = cosmosWorldStep(world, 10.0);
    if (r < 0) {                                    // skipped: ask the error slot
        System.out.println("skipped: " + r + " err=" + abiLastErrorCode());
        break;
    }
    advancedMs += r;                                // success reports milliseconds
}
System.out.printf("advanced %.2f hours%n", advancedMs / 3.6e6);

String[] names = {"Mercury", "Venus", "Earth", "Mars", "Jupiter", "Saturn", "Uranus", "Neptune"};
try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);           // Vec3
    for (int i = 0; i < bodies.length; i++) {
        cosmosBodyTranslationOut(world, bodies[i], p.address());
        double x = p.get(ValueLayout.JAVA_DOUBLE, 0);
        double y = p.get(ValueLayout.JAVA_DOUBLE, 8);
        System.out.printf("%-8s longitude %6.2f deg   r = %.3e m%n",
                names[i], Math.toDegrees(Math.atan2(y, x)), Math.hypot(x, y));
    }
}
cosmosWorldDestroy(world);
```

Compare against theory: a day sweeps `v*t/r`, so Mercury ~4.1 deg, Venus ~1.6 deg, Earth
~1.0 deg, Neptune ~0.006 deg. The printed longitudes are the simulated values, and the gap
is that day's numerical error — which is the entry point for the next experiment.

**Turn it into an experiment**: switch argument 4 of `cosmosWorldCreate` from `2` (Yoshida4)
to `0` (RapierForce, first-order semi-implicit) or `4` (ForestRuth8) and compare the day's
longitude error, or raise argument 5 (`verlet_substeps`) from 1 to 8 and watch the error fall.

### Demo two: the Earth-Moon system and the Hill radius

Four things this lesson teaches:

1. **Change the central body**: `cosmosWorldSetCentralBody(world, 3)` puts Earth at the origin
   and `cosmosWorldAddCelestial(world, 3, 4)` enables its degree-4 spherical-harmonic field
   (the J2 term lives there).
2. **Several gravity sources**: `cosmosWorldAddMoon(world, 0)` registers the Moon as a source
   too; the index is the position in the built-in moon table (0 = the Moon) and an
   out-of-range index returns `-1` instead of being clamped.
3. **The Hill radius**: `cosmosHillRadiusFor(world, body, a, e)` evaluates
   `r_H = a(1-e)*(m/3M)^(1/3)` — how far a satellite can hold its own gravity. It returns
   `NaN` with no central body or an unknown body handle, and clamps the eccentricity to
   `0..=1`.
4. **Same day, orbits many orders of magnitude apart**: the Moon (3.844e8 m) sweeps 13.2 deg
   a day, a GEO satellite (4.2164e7 m) goes round more than once.

```java
final double GM_EARTH = 3.986004418e14;             // m^3/s^2

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
cosmosWorldSetCentralBody(world, 3);                // Earth at the origin
cosmosWorldAddCelestial(world, 3, 4);               // Earth's field, degree 4
if (cosmosWorldAddMoon(world, 0) < 0)               // the Moon as a gravity source
    throw new IllegalStateException("moon source: " + abiLastErrorCode());

long moon = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        7.342e22, 3.844e8, 0, 0, 0, 1022.0, 0, 1.7374e6));   // 384 400 km, 1.022 km/s
long geo = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, 4.2164e7, 0, 0, 0, 3074.7, 0, 10.0));        // 42 164 km, 3.0747 km/s

for (int s = 0; s < 8640; s++) {                    // one day
    if (cosmosWorldStep(world, 10.0) < 0) { System.out.println("skipped"); break; }
}

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24);
    cosmosBodyTranslationOut(world, moon, p.address());
    double mx = p.get(ValueLayout.JAVA_DOUBLE, 0);
    double my = p.get(ValueLayout.JAVA_DOUBLE, 8);
    System.out.printf("moon r = %.4e m, phase %6.2f deg%n",
            Math.hypot(mx, my), Math.toDegrees(Math.atan2(my, mx)));

    // Same formula, mass ratios five orders of magnitude apart
    System.out.printf("moon   Hill = %.3e m%n", cosmosHillRadiusFor(world, moon, 3.844e8, 0.0549));
    System.out.printf("GEO    Hill = %.3e m%n", cosmosHillRadiusFor(world, geo, 4.2164e7, 0.0));
}
cosmosWorldDestroy(world);
```

Compare against theory: the Moon's phase advances about 13.2 deg a day (360/27.3 d); its Hill
radius is ~6.2e7 m — roughly a sixth of its orbital radius, which is why it stays bound —
while a 1 t GEO satellite has a Hill radius of only ~1.6 m: satellites are held by station
keeping, not by their own gravity. Earth's own Hill sphere around the Sun is the familiar
~1.5e9 m, and the two differ by exactly the cube root of the mass ratio.

**Turn it into an experiment**: swap the Moon for Mars' Phobos (a = 9.376e6 m, v = 2138 m/s,
m = 1.06e16 kg) and recompute the Hill radius to see why it is falling onto Mars, or change
`cosmosWorldAddMoon(world, 0)` to `(world, 1)` (a different moon) and compare the source index.

### Demo three: a binary system (circumbinary planet + slingshot)

Five things this lesson teaches:

1. **Multi-star needs no new API**: insert each star as an ordinary dynamic body and call
   `cosmosWorldAddNBody(world, body, mass)` once per star; the world then applies Newtonian
   pairwise attraction between **every** dynamic body. The last argument of `cosmosWorldCreate`
   is the squared softening length (`(5e9)^2` here), which keeps a close pass from going singular.
2. **The binary orbit**: two equal 1 M_sun stars, `d = 0.2 AU` apart, circular. Each sits `d/2`
   from the barycentre at `v = sqrt(G*M/(2d)) = 47.1 km/s`, period ~23 days.
3. **A P-type (circumbinary) planet**: at `1 AU`, five binary separations out (the stable zone
   is usually >= 2.5-3), moving as if the pair were one 2 M_sun star: `v = sqrt(2GM/r) = 42.1 km/s`.
4. **A slingshot is aimed at where the star will be**: the star moves, so aiming at its current
   position misses. On a circular orbit `theta = v*t/r`, so aim at the point it reaches after
   `t` and add an **impact parameter** — that offset is the flyby distance.
5. **Where the energy comes from**: the probe is 1000 kg and the star 2e30 kg, 27 orders of
   magnitude apart, so the star barely changes speed while the probe takes part of the star's
   orbital energy (+27% measured here).

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

double d = 0.2 * AU, r = d / 2.0;
double vStar = Math.sqrt(G * M_SUN / (2.0 * d));          // 47.1 km/s

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, -r, 0, 0, 0, -vStar, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN,  r, 0, 0, 0,  vStar, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);                  // pairwise attraction: one missing and it is not a binary
cosmosWorldAddNBody(world, starB, M_SUN);

// P-type planet: 1 AU, orbiting the barycentre as one 2 M_sun star
double rp = 1.0 * AU, vp = Math.sqrt(G * 2.0 * M_SUN / rp);
long planet = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        3.0e24, rp, 0, 0, 0, vp, 0, 7.0e7));

// Slingshot: aim where starB will be after tEnc, plus a 4e9 m impact parameter
double tEnc = 2.0e5;                                       // about 2.3 days
double theta = vStar * tEnc / r;                           // angle the star sweeps
double bx = r * Math.cos(theta), by = r * Math.sin(theta);
double sx = bx + 3.0e10, sy = by - 3.0e10;                 // launch point
double ax = bx + 4.0e9,  ay = by + 4.0e9;                  // aim point
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment v = arena.allocate(24), p = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    for (int s = 0; s < 20000; s++) {                      // 2e5 s, 10 s per step
        if (cosmosWorldStep(world, 10.0) < 0) break;
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    cosmosBodyTranslationOut(world, starA, p.address());
    double ax2 = p.get(ValueLayout.JAVA_DOUBLE, 0), ay2 = p.get(ValueLayout.JAVA_DOUBLE, 8);
    cosmosBodyTranslationOut(world, starB, p.address());
    double bx2 = p.get(ValueLayout.JAVA_DOUBLE, 0), by2 = p.get(ValueLayout.JAVA_DOUBLE, 8);

    System.out.printf("probe %.1f -> %.1f km/s (%+.1f%%)%n",
            v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
    System.out.printf("binary separation %.4f AU (started at %.4f AU)%n",
            Math.hypot(bx2 - ax2, by2 - ay2) / AU, d / AU);
}
cosmosWorldDestroy(world);
```

Measured (and asserted by the test in this repository): the probe goes from **214 km/s to
271 km/s (+27%)**, the binary separation holds to 0.2 AU +/- 0.8%, the circumbinary planet's
radius drifts less than 5%, and the total four-body momentum is conserved to within `1e-6`.

**Turn it into an experiment**: move the impact parameter from `4e9` to `1e9` and `1e10` to see
that a smaller offset buys more speed but is harder to aim; lower the softening from `(5e9)^2`
to `(1e9)^2` and watch the close-pass accuracy change; or launch a twin probe in the opposite
direction to verify that meeting a star head-on slows you down while trailing it speeds you up.

### Demo four: a three-star system (hierarchical triple + slingshot)

Four things this lesson teaches:

1. **How to place a hierarchical triple**: an inner 0.2 AU binary plus a third star at 5 AU.
   The outer star does not orbit "the inner pair": the whole system orbits the **total**
   barycentre, with `v_rel = sqrt(G*3M/d_out)`, the AB pair taking `d_out/3` (it is the 2M side)
   and C taking `2*d_out/3`. That way the initial momentum is zero and the system does not drift.
2. **All three need registering**: three calls to `cosmosWorldAddNBody`. Skip one and that star
   stops pulling on anything.
3. **Second slingshot**: the outer star moves at only ~15 km/s, so over the encounter it has
   barely moved and aiming at its position plus an offset is enough — no prediction needed.
4. **Why the hierarchy is stable**: the outer-to-inner period ratio is far above one (~90:1
   here), so the inner pair behaves like a single 2 M_sun point under the third star's tide —
   which is exactly why P-type planets exist.

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// inner binary: 0.2 AU, 1 M_sun + 1 M_sun
double dIn = 0.2 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));

// outer: a third 1 M_sun star at 5 AU; the whole system orbits the barycentre with zero net momentum
double dOut = 5.0 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot);            // the AB pair (2M) moves slower
double vC  = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot);           // where the AB barycentre sits
double c0  =  dOut * (2.0 * M_SUN / mTot);     // where C sits

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e9) * (5.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);       // without this one the third star is decoration

// Slingshot: the outer star is slow, so aim at its position 1.6e5 s out plus a 3.5e9 m offset
double tEnc = 1.6e5;
double cx = c0, cy = vC * tEnc;
double sx = cx + 3.0e10, sy = cy - 3.0e10;
double ax = cx + 3.5e9,  ay = cy + 3.5e9;
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, sx, sy, 0, (ax - sx) / tEnc, (ay - sy) / tEnc, 0, 10.0));

for (int s = 0; s < 16000; s++) {
    if (cosmosWorldStep(world, 10.0) < 0) break;
}
cosmosWorldDestroy(world);
```

Measured: both the inner separation and the AB-C distance hold to within 5%, and the probe's
speed changes by more than 3% after one pass.

**Turn it into an experiment**: shrink the outer orbit from 5 AU to 1.5 AU and watch the
hierarchy fail (the period ratio drops to ~10:1 and the inner pair starts being torn); send the
probe past the outer star first and then through the inner pair for a **chained slingshot** (the
classic gravity-assist relay); or reweight the stars 2:1:0.5 and watch the barycentre shift.

### Demo five: an asteroid belt (one description, a hundred thousand rocks on demand)

Four things this lesson teaches:

1. **A belt is not a body list, it is an orbit family plus a seed**: `CosmosBeltSpec` is 112
   bytes (semi-major-axis range, eccentricity range, inclination range, true-anomaly range,
   radius range, nominal population, seed), and `cosmosBeltParticle(spec, index, out)` derives
   one body from it. A hundred thousand rocks cost one description, not a hundred thousand rigid bodies.
2. **The same index is always the same body**, so a save file only has to keep the description
   and the indices line up on replay; changing `seed` gives a different belt.
3. **The near-field query is a sample, not an enumeration**:
   `cosmosBeltParticlesNear(spec, frame, x, y, z, radius, budget, out, capacity, outWritten)`
   costs `budget`, not the population, and reports `COSMOS_SPEC_TRUNCATED` with `written`
   filled to capacity instead of silently dropping hits.
4. **Validate before deriving**: `cosmosBeltValidate` rejects `e_max >= 1` or an inverted
   semi-major-axis range before anything is produced.

```java
// CosmosBeltSpec is a 112-byte repr(C) record: parent@0, mu@8, a_min@16, a_max@24,
// e_min@32, e_max@40, inc_min@48, inc_max@56, phase_min@64, phase_max@72,
// radius_min@80, radius_max@88, count@96, seed@104
public static native int cosmosBeltValidate(long spec);
public static native int cosmosBeltParticle(long spec, long index, long outParticle);
public static native int cosmosBeltParticlesNear(long spec, int frame, double x, double y, double z,
        double radius, int budget, long outParticles, int capacity, long outWritten);

final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, 0.0);
int root = cosmosFrameAddRoot(world);                      // the frame the belt hangs under

try (Arena arena = Arena.ofConfined()) {
    MemorySegment spec = arena.allocate(112, 8);           // CosmosBeltSpec
    spec.set(ValueLayout.JAVA_INT, 0, root);               // parent
    spec.set(ValueLayout.JAVA_DOUBLE, 8, G * M_SUN);       // mu: the Sun
    spec.set(ValueLayout.JAVA_DOUBLE, 16, 2.2 * AU);       // a_min: inner edge of the main belt
    spec.set(ValueLayout.JAVA_DOUBLE, 24, 3.3 * AU);       // a_max
    spec.set(ValueLayout.JAVA_DOUBLE, 32, 0.0);            // e_min
    spec.set(ValueLayout.JAVA_DOUBLE, 40, 0.2);            // e_max
    spec.set(ValueLayout.JAVA_DOUBLE, 48, 0.0);            // inc_min
    spec.set(ValueLayout.JAVA_DOUBLE, 56, 0.2);            // inc_max
    spec.set(ValueLayout.JAVA_DOUBLE, 64, 0.0);            // phase_min
    spec.set(ValueLayout.JAVA_DOUBLE, 72, 2 * Math.PI);    // phase_max
    spec.set(ValueLayout.JAVA_DOUBLE, 80, 1.0e3);          // radius_min
    spec.set(ValueLayout.JAVA_DOUBLE, 88, 5.0e5);          // radius_max
    spec.set(ValueLayout.JAVA_LONG, 96, 100_000L);         // count: the nominal population
    spec.set(ValueLayout.JAVA_LONG, 104, 42L);             // seed: change it for another belt

    if (cosmosBeltValidate(spec.address()) != 0)
        throw new IllegalStateException("belt spec rejected: " + abiLastErrorCode());

    // Derive body 7: its position is in the belt's parent frame, its radius in range
    MemorySegment p = arena.allocate(40, 8);               // CosmosBeltParticle
    cosmosBeltParticle(spec.address(), 7, p.address());
    System.out.printf("body 7: frame=%d  (%.3e, %.3e, %.3e) m, R=%.0f m%n",
            p.get(ValueLayout.JAVA_INT, 0),
            p.get(ValueLayout.JAVA_DOUBLE, 8),
            p.get(ValueLayout.JAVA_DOUBLE, 16),
            p.get(ValueLayout.JAVA_DOUBLE, 24),
            p.get(ValueLayout.JAVA_DOUBLE, 32));

    // Near-field sample for rendering: the cost is the budget, not the population
    MemorySegment hits = arena.allocate(40L * 64, 8);
    MemorySegment written = arena.allocate(4);
    int status = cosmosBeltParticlesNear(spec.address(), root,
            2.7 * AU, 0.0, 0.0, 10.0 * AU, 20_000,
            hits.address(), 64, written.address());
    System.out.printf("%d hits (status=%d%s)%n",
            written.get(ValueLayout.JAVA_INT, 0), status,
            status != 0 ? ", truncated by capacity" : "");
}
cosmosWorldDestroy(world);
```

Measured by the three tests in this repository: the same `index` derives bit-identical twice,
a different `seed` derives a different belt; 200 sampled bodies all fall inside
`[a_min(1-e_max), a_max(1+e_max)]` with radii in the declared range; a `capacity = 16` query
with a huge radius reports truncation and fills all 16 slots; and `e_max = 1.5` or an inverted
range is rejected by `cosmosBeltValidate`.

**Turn it into an experiment**: change `seed` from 42 to 43 and watch the same indices land on
a different belt; raise `radius_max` to `1e6` to see how the "big rocks" spread (that is what
size-filtered rendering keys on); set `count` from 100 000 to a million and confirm the cost
per derived body does not move, because `count` only weights the sampling and is never iterated.

### Demo six: a chained slingshot (two assists in one pass)

Five things this lesson teaches:

1. **Keep the system compact**: a 0.05 AU inner binary and a 0.3 AU outer star. The hierarchy
   still roughly holds, but one crossing takes days, which is what the 10 s step cap can afford.
2. **A chain is not two aims, it is one aim plus the first deflection steering the probe into
   the second target**: come in along `-x` from outside the outer star with an `8e9 m` offset in
   `y`; gravity bends the probe inward, so it points at the inner pair by itself.
3. **Measured**: closest approach to the outer star `0.82e9 m`, speed 200 -> **385 km/s** on the
   way out of that pass; then within `10e9 m` of the inner pair, final speed **290 km/s (+45%)**.
4. **The second pass can add or subtract**: the kick depends on the inner pair's phase and the
   flyby geometry. A chain buys two encounters, not two gifts — move the offset to `12e9` /
   `14e9` and the second approach falls to `20e9+` with the net dropping to `+2%` / `-13%`.
5. **Test failures with `r < 0`**: `cosmosWorldStep` returns milliseconds on success.

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;

// Compact hierarchical triple: 0.05 AU inner binary, 0.3 AU outer star (placed as in demo four)
double dIn = 0.05 * AU, rIn = dIn / 2.0;
double vIn = Math.sqrt(G * M_SUN / (2.0 * dIn));
double dOut = 0.3 * AU, mTot = 3.0 * M_SUN;
double vRel = Math.sqrt(G * mTot / dOut);
double vAB = vRel * (M_SUN / mTot), vC = vRel * (2.0 * M_SUN / mTot);
double ab0 = -dOut * (M_SUN / mTot), c0 = dOut * (2.0 * M_SUN / mTot);

long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (2.0e9) * (2.0e9));
long starA = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 - rIn, 0, 0, 0, vAB - vIn, 0, 7.0e8));
long starB = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, ab0 + rIn, 0, 0, 0, vAB + vIn, 0, 7.0e8));
long starC = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        M_SUN, c0, 0, 0, 0, vC, 0, 7.0e8));
cosmosWorldAddNBody(world, starA, M_SUN);
cosmosWorldAddNBody(world, starB, M_SUN);
cosmosWorldAddNBody(world, starC, M_SUN);

// The probe: 3e10 m outside the outer star, along -x, with an 8e9 m offset in y
long probe = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
        1000.0, c0 + 3.0e10, 8.0e9, 0, -2.0e5, 0, 0, 10.0));

try (Arena arena = Arena.ofConfined()) {
    MemorySegment p = arena.allocate(24), v = arena.allocate(24);
    cosmosBodyLinvelOut(world, probe, v.address());
    double v0 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    double minC = Double.POSITIVE_INFINITY, minAB = Double.POSITIVE_INFINITY;
    for (int s = 0; s < 30000; s++) {                      // 3e5 s, 10 s per step
        if (cosmosWorldStep(world, 10.0) < 0) break;

        cosmosBodyTranslationOut(world, probe, p.address());
        double px = p.get(ValueLayout.JAVA_DOUBLE, 0), py = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starC, p.address());
        minC = Math.min(minC, Math.hypot(px - p.get(ValueLayout.JAVA_DOUBLE, 0),
                                         py - p.get(ValueLayout.JAVA_DOUBLE, 8)));

        cosmosBodyTranslationOut(world, starA, p.address());
        double ax = p.get(ValueLayout.JAVA_DOUBLE, 0), ay = p.get(ValueLayout.JAVA_DOUBLE, 8);
        cosmosBodyTranslationOut(world, starB, p.address());
        double bx = p.get(ValueLayout.JAVA_DOUBLE, 0), by = p.get(ValueLayout.JAVA_DOUBLE, 8);
        minAB = Math.min(minAB, Math.hypot(px - (ax + bx) / 2.0, py - (ay + by) / 2.0));
    }

    cosmosBodyLinvelOut(world, probe, v.address());
    double v1 = Math.hypot(v.get(ValueLayout.JAVA_DOUBLE, 0), v.get(ValueLayout.JAVA_DOUBLE, 8));

    System.out.printf("outer star pass %.2e m; then inner pair %.2e m%n", minC, minAB);
    System.out.printf("speed %.1f -> %.1f km/s (%+.0f%%)%n", v0 / 1e3, v1 / 1e3, (v1 / v0 - 1.0) * 100.0);
}
cosmosWorldDestroy(world);
```

The test asserts exactly those three numbers: the outer pass inside `2e9 m`, the inner approach
inside `1.5e10 m`, the first kick above 1.5x the entry speed, and the final speed more than 20%
away from it.

**Turn it into an experiment**: move the offset from `8e9` to `12e9` / `14e9` and watch the
second approach retreat past `20e9 m` while the net flips negative; tighten the inner binary
from 0.05 to 0.02 AU to see whether the second kick gets stronger; or lighten the outer star to
0.5 M_sun and check that the first kick shrinks while the inner pair gets easier to hit.

### Demo seven: previewing a ring of N stars

Five things this lesson teaches:

1. **The ring speed has to come from the real ring force**:
   `v = sqrt(G*m/(4R) * sum_{k=1..N-1} csc(pi*k/N))`. The enclosed-mass shortcut
   (`sqrt(G*N*M/2R)`) gives the wrong initial speed — measured that way a three-star ring
   wobbles *more* than a five-star one, which is your speed being wrong, not the physics.
2. **A preview is "run a few crossing times and record the worst radius deviation"**, with
   `t_cross = sqrt(R^3/(G*N*M))`.
3. **Measured (R = 0.02 AU, six crossing times)**: N=2 -> 1.6%, N=3 -> 2.6%, N=4 -> 3.7%,
   N=5 -> 4.9%: monotone, and the binary is the steadiest.
4. **Rings with N >= 4 are unstable on longer timescales** (Maxwell's criterion): at eight
   crossings the deviation roughly doubles, and after a few dozen the ring tears apart. That is
   the value of a preview: measure the deviation curve instead of guessing.
5. **The same inputs must reproduce**: there is no randomness here, so two runs of the same
   parameters agree bit for bit — which is why the preview can live in a regression test.

```java
// The correct circular speed for n equal stars on a ring
static double ringSpeed(int n, double radius) {
    double sum = 0.0;
    for (int k = 1; k < n; k++) sum += 1.0 / Math.sin(Math.PI * k / n);
    return Math.sqrt(6.6743e-11 * 1.98892e30 * sum / (4.0 * radius));
}

// Run `crossings` crossing times and return the worst relative radius deviation
static double preview(int n, double radius, double crossings) {
    final double M_SUN = 1.98892e30;
    long world = cosmosWorldCreate(10.0, 8, 1, 2 /* Yoshida4 */, 1, (5.0e8) * (5.0e8));
    double v = ringSpeed(n, radius);

    long[] stars = new long[n];
    for (int i = 0; i < n; i++) {
        double th = 2.0 * Math.PI * i / n;
        stars[i] = cosmosWorldInsertBody(world, cosmosSatelliteBuilder(
                M_SUN, radius * Math.cos(th), radius * Math.sin(th), 0,
                -v * Math.sin(th), v * Math.cos(th), 0, 7.0e8));
    }
    for (long s : stars) cosmosWorldAddNBody(world, s, M_SUN);

    double tCross = Math.sqrt(radius * radius * radius / (6.6743e-11 * n * M_SUN));
    int steps = (int) (crossings * tCross / 10.0);
    double worst = 0.0;

    try (Arena arena = Arena.ofConfined()) {
        MemorySegment p = arena.allocate(24);
        for (int s = 0; s < steps; s++) {
            if (cosmosWorldStep(world, 10.0) < 0) break;
            if (s % 50 != 0) continue;
            for (long star : stars) {
                cosmosBodyTranslationOut(world, star, p.address());
                double r = Math.hypot(p.get(ValueLayout.JAVA_DOUBLE, 0),
                                      p.get(ValueLayout.JAVA_DOUBLE, 8));
                worst = Math.max(worst, Math.abs(r - radius) / radius);
            }
        }
    }
    cosmosWorldDestroy(world);
    return worst;
}

// Preview three configurations
double radius = 0.02 * 1.495978707e11;
System.out.printf("N=2 %.1f%%   N=3 %.1f%%   N=5 %.1f%%%n",
        preview(2, radius, 6) * 100.0,
        preview(3, radius, 6) * 100.0,
        preview(5, radius, 6) * 100.0);
```

**Turn it into an experiment**: push N to 7 and 10 and watch the deviation climb; double R (a
longer crossing time, a relatively smaller softening) and see whether the same N gets steadier;
or perturb each mass by 10% and verify that breaking the symmetry collapses the ring — the
deviation curve turns exponential instead of creeping.

### Demo eight: Hou Yi shoots nine suns (ten suns, nine arrows, one planet re-evolving)

This is the lesson that puts every earlier piece together, and the only one where the physics and
the myth disagree.

**The myth**: ten suns rose at once, scorching the crops and the forests; Hou Yi shot down nine,
one remained, and the world calmed.
**The physics**: the planet's speed was matched to the **total mass of ten suns**. Shoot nine and
the field drops to a tenth while the planet's velocity is unchanged — it is no longer bound and
simply leaves. So "the world calmed down" needs a second effect to take that energy away (a dust
disc's drag, or one more arrow).

Six things this lesson teaches:

1. **How to place ten suns**: one at the barycentre, nine on a 0.05 AU ring. The ring speed is
   not a guess — it is the centre's pull plus the neighbours':
   `v = sqrt(G*M/R + G*m/(4R) * sum csc(pi k/9))`, about 277 km/s here.
2. **The planet, relative to the suns**: at 0.3 AU with the circular speed for ten solar masses,
   `v = sqrt(G*10M/r) = 172 km/s`, a period of `2*pi*r/v` around 19 days.
3. **"Shooting" is a world rebuild in the ABI**: `mps-cosmos` has no "remove body" and no "set
   velocity" entry (the published C ABI is additive and frozen). So the nine arrows are written
   as: **read the planet's state, destroy the world, rebuild it with one sun, carry the state
   across unchanged**. The state is continuous, the world is not — which is exactly the break the
   myth describes.
4. **Right after the arrows the planet stops obeying**: same position, same speed, but the escape
   speed is only `sqrt(2GM/r) = 77 km/s` while it carries 172 km/s — **2.24 times escape**.
   After 5e4 s its radius grows from 4.488e10 m to 4.557e10 m.
5. **The planet re-evolves**: scale the speed down to the new circular value
   `sqrt(GM/r) = 54 km/s` (that is 69% of the kinetic energy gone, i.e. the disc or the second
   arrow), and at the same radius the orbit now holds to 1% with a period of 61 days — exactly
   sqrt(10) times the old one (19 x sqrt(10) ~ 60).
6. **Temperature goes with it**: irradiance scales as (number of suns)/r^2, so ten suns put ten
   units on the planet and one sun puts one — a tenfold drop at the same radius. That is the
   quantitative version of "the world calmed down".

```java
final double G = 6.6743e-11, M_SUN = 1.98892e30, AU = 1.495978707e11;
final int N_SUNS = 10;
final double RING_R = 0.05 * AU, PLANET_R = 0.3 * AU, PLANET_MASS = 5.972e24;

// The correct ring speed: the centre's pull plus the ring neighbours'
static double ringSpeed(int ring, double radius) {
    double sum = 0.0;
    for (int k = 1; k < ring; k++) sum += 1.0 / Math.sin(Math.PI * k / ring);
    double central = 6.6743e-11 * 1.98892e30 / radius;
    double neighbours = 6.6743e-11 * 1.98892e30 / (4.0 * radius) * sum;
    return Math.sqrt(central + neighbours);
}

static long sun(long world, double mass, double px, double py, double pz,
                double vx, double vy, double vz) {
    long b = cosmosWorldInsertBody(world,
            cosmosSatelliteBuilder(mass, px, py, pz, vx, vy, vz, 7.0e8));
    cosmosWorldAddNBody(world, b, mass);           // every sun needs its n-body mass
    return b;
}

// ── Phase one: ten suns ──
long w1 = cosmosWorldCreate(10.0, 1 /* solver */, 0 /* ccd */, 2 /* Yoshida4 */, 1, (2.0e9) * (2.0e9));
sun(w1, M_SUN, 0, 0, 0, 0, 0, 0);                  // the sun at the barycentre
double vRing = ringSpeed(N_SUNS - 1, RING_R);
for (int i = 0; i < N_SUNS - 1; i++) {
    double th = 2.0 * Math.PI * i / (N_SUNS - 1);
    sun(w1, M_SUN, RING_R * Math.cos(th), RING_R * Math.sin(th), 0,
            -vRing * Math.sin(th), vRing * Math.cos(th), 0);
}
double v10 = Math.sqrt(G * N_SUNS * M_SUN / PLANET_R);   // 172 km/s
long planet = cosmosWorldInsertBody(w1, cosmosSatelliteBuilder(
        PLANET_MASS, PLANET_R, 0, 0, 0, v10, 0, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w1, 10.0);   // 5e4 s
double[] state = readState(w1, planet);                     // {x, y, z, vx, vy, vz}
cosmosWorldDestroy(w1);

// ── The nine arrows: carry the state into a world that only has one sun ──
long w2 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w2, M_SUN, 0, 0, 0, 0, 0, 0);
long survivor = cosmosWorldInsertBody(w2, cosmosSatelliteBuilder(PLANET_MASS,
        state[0], state[1], state[2], state[3], state[4], state[5], 7.0e7));

double r0 = Math.hypot(state[0], state[1]);
double v0 = Math.hypot(state[3], state[4]);
System.out.printf("after the arrows: v = %.1f km/s, escape = %.1f km/s (%.2fx)%n",
        v0 / 1e3, Math.sqrt(2 * G * M_SUN / r0) / 1e3, v0 / Math.sqrt(2 * G * M_SUN / r0));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w2, 10.0);
double[] drifting = readState(w2, survivor);
System.out.printf("after 5e4 s: radius %.4e -> %.4e m (leaving)%n",
        r0, Math.hypot(drifting[0], drifting[1]));
cosmosWorldDestroy(w2);

// ── Phase three: the disc (or one more arrow) takes the excess energy away ──
long w3 = cosmosWorldCreate(10.0, 1, 0, 2, 1, (2.0e9) * (2.0e9));
sun(w3, M_SUN, 0, 0, 0, 0, 0, 0);
double r3 = Math.hypot(drifting[0], drifting[1]);
double vCirc = Math.sqrt(G * M_SUN / r3);
double k = vCirc / Math.hypot(drifting[3], drifting[4]);   // ~0.314
long settled = cosmosWorldInsertBody(w3, cosmosSatelliteBuilder(PLANET_MASS,
        drifting[0], drifting[1], drifting[2],
        drifting[3] * k, drifting[4] * k, drifting[5] * k, 7.0e7));

for (int s = 0; s < 5000; s++) cosmosWorldStep(w3, 10.0);
double[] after = readState(w3, settled);
System.out.printf("phase three: radius %.4e -> %.4e m, period %.1f days (Kepler at 0.3 AU ~ 61)%n",
        r3, Math.hypot(after[0], after[1]), 2 * Math.PI * r3 / vCirc / 86400.0);
cosmosWorldDestroy(w3);
```

`readState(world, body)` is just `cosmosBodyTranslationOut` plus `cosmosBodyLinvelOut`, read into
six doubles — the same helper the earlier lessons use.

The test in this repository pins all three phases: phase one drifts 0.14%, phase two leaves at
2.24 times escape speed with a growing radius, and phase three holds its radius to 1% with a
period on the Kepler value for 0.3 AU.

#### Extension one: the sqrt(N) law (same radius, only the sun count changes)

Make the sun count a parameter, keep the planet at the same 0.5 AU, and the circular speed has to
follow `v = sqrt(G*N*M/r)` with a period following `1/sqrt(N)`. The tests in this repository run
N = 1, 3 and 10 and check the speed to 2%, the radius to 5%, and the period ratios against the
analytic values:

| Suns N | circular speed at 0.5 AU | period |
| --- | --- | --- |
| 1 | 42.1 km/s | 129 days |
| 3 | 73.0 km/s | 74.5 days |
| 10 | 133.2 km/s | 40.8 days |

In other words, one more sun does not mean "a bit faster": it means **sqrt(N) times faster and
1/sqrt(N) as long**. That is also why the planet laps in 19 days under ten suns versus 61 under
one — exactly sqrt(10).

#### Extension two: shoot only some of the suns and the planet stays on an ellipse

Whether the planet is still bound after the arrows depends on one ratio: **its speed divided by
the escape speed of the surviving k suns at that radius, which is sqrt(5/k)** (the velocity
corresponds to a circular orbit around ten suns; escape corresponds to 2k).

| Suns left, k | v / v_esc = sqrt(5/k) | Outcome |
| --- | --- | --- |
| 10 (no arrows) | 0.71 | circular: 0.3 AU, 19 days |
| 6 (shoot 4) | 0.91 | **bound ellipse**: a ~ 0.90 AU, e ~ 0.67, perihelion 0.3 AU, aphelion 1.5 AU, period ~127 days |
| 5 (shoot 5) | 1.00 | **exactly parabolic** — the threshold; one more arrow and the planet is lost |
| 1 (shoot 9) | 2.24 | hyperbolic flyout (the main lesson above) |

For the k = 6 ellipse the test asserts three things: the specific energy is negative (bound), the
semi-major axis from vis-viva is larger than the current radius, and the eccentricity lands in
0.5..0.85 — then it runs a little further to confirm the radius is climbing toward aphelion. So
"how many suns should Hou Yi shoot" has a physical answer: **five is the threshold, and the planet
only has a home if six or more survive**.

**Turn it into an experiment**: set `N_SUNS` to 100 and check that the required speed really is
sqrt(100) = 10 times larger; or shoot only four and let the planet run the full 127 days, then
verify it returns to perihelion at exactly 0.3 AU (a full ellipse is about 1.1e7 s, a million
steps at the 10 s cap, so build with `--release` for that one).

## Practical test: a three-stage rocket reaches orbit (Java)

This is the one demo that is a **practical test** rather than a lesson. A Saturn-V-class
three-stage launcher lifts off from the equator, follows a fixed pitch program, separates twice,
and has to insert a bounded low Earth orbit after about 868 s. The ascent is integrated by the real engine —
`mps-cosmos` supplies Earth's zonal field, the exponential atmosphere and the shared-memory
command ring — and every number below is asserted on every run by
`crates/mps-test/src/cosmos/rocket.rs`, mirrored through the JNI surface by
`crates/mps-test/src/jni/jni_rocket.rs`.

### The vehicle (real-order, Saturn-V class)

| stage | dry mass | propellant | thrust | Isp | mass flow | full burn | ideal Δv |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 (S-IC-like) | 130 000 kg | 2 150 000 kg | 34.5 MN | 263 s | 13 376.505 kg/s | 160.730 s | 3 281.195 m/s |
| 2 (S-II-like) | 40 000 kg | 450 000 kg | 5.0 MN | 421 s | 1 211.064 kg/s | 371.574 s | 4 177.955 m/s |
| 3 (S-IVB-like) | 12 000 kg | 105 000 kg | 1.0 MN | 421 s | 242.213 kg/s | 433.503 s | 2 730.650 m/s |
| payload | 100 000 kg | — | — | — | — | — | — |

Liftoff mass **2 987 000 kg**, stage-1 thrust-to-weight **1.1778**, total ideal Δv
**10 189.800 m/s**. Stacked mass at each ignition is the mass of everything above that stage plus
the stage itself, which is what makes the three Tsiolkovsky terms add up.

### Three ABI facts that shape the design

1. **Mass is build-time only.** `rigid_body_builder_set_additional_mass` is the only writer, so a
   body cannot lose propellant while it burns. The workaround is not to pretend: the stage keeps
   its ignition mass `m0` and the *thrust force* is scaled by `m0/m(t)`, so the acceleration the
   body actually feels is `T/m(t)` — exactly the variable-mass answer. The one term that stays
   wrong is drag, which the engine divides by the constant `m0`; that under-estimates the drag
   loss by at most 3.6x (at S-IC cutoff `837/2987 = 0.28`), about **48 m/s** of ledger
   uncertainty — small enough to be inside the tolerance, and stated rather than hidden.
2. **There is no "remove body" entry**, so a staging event is *read the state, destroy the world,
   build the next stage's world, carry the state across* — the same trick the Hou Yi demo uses for
   its arrows. Three stages means three worlds, and the third one survives to fly the coast.
3. **There is no "add force" C entry either.** Thrust goes through the shared-memory arena
   (`CommandType 0 = AddForce`), one command per step, so the loop looks like the arena example:
   write a force, commit, step, read the state back.

### The program

```java
// MPSNative declares the natives; this file is the program.
static final int    EARTH = 3;                       // 0 = Sun .. 9 = Neptune
static final double MU = 3.9860044147e14;            // m^3/s^2
static final double RE = 6_378_136.3e0;              // m — the engine's altitude basis
static final double G0 = 9.80665, DT = 0.5;

// dry, propellant, thrust, Isp per stage (bottom first)
static final double[][] ST = {
    {130_000, 2_150_000, 34_500_000, 263},
    { 40_000,   450_000,  5_000_000, 421},
    { 12_000,   105_000,  1_000_000, 421},
};
static final double PAYLOAD = 100_000;

// (time since liftoff [s], elevation above the local horizon [deg]) — a constant table,
// not a tuned feedback loop; see lesson 4 for why holding one angle cannot work.
static final double[][] PITCH = {{10, 90}, {153, 31.6}, {599, 19.6}, {1134, 3.5}};

static double stackedMass(int stage) {               // mass at this stage's ignition
    double m = PAYLOAD;
    for (int i = stage; i < ST.length; i++) m += ST[i][0] + ST[i][1];
    return m;
}

static double elevation(double t) {
    for (int i = PITCH.length - 1; i >= 0; i--)
        if (t >= PITCH[i][0]) return Math.toRadians(PITCH[i][1]);
    return Math.toRadians(PITCH[0][1]);
}

/** One stage: a fresh world, Earth with J2 + atmosphere, the body, and an arena for thrust. */
static long launch(int stage, double[] state, double[] speedSum) { ... }

// per step, inside the burn:
double m        = m0 - mdot * t;                     // what the mass WOULD be
double thrust   = ST[stage][2] * m0 / m;             // so a = F/m0 = T/m  (fact 1)
double el       = elevation(t);
double fx = thrust * Math.cos(el) * east.x, ... ;    // along-track + local vertical
writeCommand(arena, 0 /*AddForce*/, 0 /*body index*/, fx, fy, fz);
commit(arena);
int r = cosmosWorldStep(world, DT);                  // drain -> integrate -> publish
```

The full program (world creation, the arena header at offsets 44/56/96/124, the pose seqlock,
the two separations and the closed-loop stage-3 cutoff) is
`crates/mps-test/src/cosmos/rocket.rs`; the Java side is the same sequence of calls, and
`crates/mps-test/src/jni/jni_rocket.rs` proves the wiring from the JNI surface.

### What one run produces

| phase | burn | delivered Δv | gravity loss | drag loss | altitude at cutoff |
| --- | --- | --- | --- | --- | --- |
| stage 1 | 160.730 s (322 steps) | 3 281.189 m/s | 494.454 m/s | 15.285 m/s | 59.518 km |
| stage 2 | 371.574 s (744 steps) | 4 177.955 m/s | 400.022 m/s | 0.176 m/s | 184.143 km |
| stage 3 | 336.000 s of 433.503 s (672 steps) | 1 940.716 m/s | -11.809 m/s | 0.0004 m/s | 173.961 km |

Cutoff at **t = 868.304 s**: altitude **173.961 km**, speed **7 836.479 m/s** against a local
circular speed of 7 799.715 m/s (**+0.471 %**). The osculating orbit is
**171.678 x 301.249 km**, `e = 0.009794`, `a = 6 614.600 km`, and it holds for one full
revolution: 5 353.852 s, 10 708 steps, specific angular momentum drifting by
`5.025e-7` relative, specific energy `-3.0130379e7 J/kg` (negative — bound).

The Δv ledger, which is the point of the test:

```text
ideal     10 189.800 m/s   (3 281.195 + 4 177.955 + 2 730.650, Tsiolkovsky per stage)
delivered  9 399.860 m/s   (3 281.189 + 4 177.955 + 1 940.716, integral of T/m(t) over the burn)
required   8 269.506 m/s   (7 371.378 speed + 882.667 gravity + 15.461 drag)
```

`ideal >= delivered >= required` is asserted, and so is the residual: **1 118.836 m/s of steering
gap** is what this guidance table costs, which is the honest way to say "a real vehicle spends its
margin on steering, not on reaching the number".

### Space weather is a switch, and it is off by default

The atmosphere is static unless you say otherwise: a quiet day and a solar maximum give the same
density. `cosmosWorldSetSpaceWeather(world, f107, f107Ref, alpha)` turns on the F10.7 proxy
(`density *= exp(alpha * (f10.7 - f10.7Ref))`; a host that wants the primitive alone can call
`space_solar_activity_density_correction`). With `alpha = 0.018` per sfu a 70 → 200 sfu swing
multiplies the density by **10.38**, so a 400 km satellite's decay changes by an order of magnitude
— and the same switch moves the 50 km drag acceleration by the same factor. Two limits worth
knowing: one `alpha` is height-independent (the real thermosphere responds far more at 400 km than
at 120 km), and the setting is a scenario parameter rather than archived state —
`cosmosWorldSpaceWeatherOut` reads it back, `restore` clears it, and a saved world comes back with
it off. The default path is bit-identical to the previous release: the launch test's numbers above
are unchanged with the switch unturned.

### Six things this lesson teaches

1. **Staging is a world rebuild**, because the published ABI is additive and has no removal
   entry. The state is continuous across the seam; the world is not.
2. **A constant-mass body plus scaled thrust reproduces variable-mass Δv exactly** — 3 281.189
   delivered against 3 281.195 ideal, a relative error of `2e-6` — and it is worth knowing exactly
   which term the trick does *not* fix (drag) instead of pretending the whole model is exact.
3. **Sample the force at the step midpoint.** The engine treats one `AddForce` as constant over
   the step, so sampling at the step start loses about **0.45 %** of the delivered Δv
   (a left-endpoint quadrature bias, not a physics error). Midpoint sampling brings the first two
   stages within `2e-6`.
4. **A single pitch angle cannot fly this vehicle.** Holding 85–90° from vertical for stages 2–3
   puts stage 2 at a thrust-to-weight of 0.72 with almost no vertical thrust, which loses to an
    8.4 m/s² gravity field; the trajectory re-enters within one burn. The four-point table above
    closes the nominal orbit. The mirror pins measured apsis limits instead of claiming a parameter
    sweep for untested pitch variants.
5. **A closed-loop cutoff is not a fuel-limited cutoff.** Stage 3 shuts down when the osculating
    apogee reaches 300 km, which leaves **23 616 kg of its 105 000 kg (22.49 %)** unburned. The corrected
    inertial gravity path shifts the pinned insertion to 171.678 × 301.249 km; the test requires a bound
    orbit with perigee above 170 km and apogee below 400 km. Asserting
   "every stage burns dry" would have been a false statement about a real launch profile; the test
   asserts what is true (stages 1 and 2 burn dry to `1e-9`, stage 3 is guided).
6. **One exponential was not an atmosphere.** The model is now the US Standard Atmosphere 1976 —
   seven analytic layers to 86 km, then the standard's own tabulated densities log-interpolated to
   1000 km — and the interesting part is that the old curve was wrong in *both* directions: below
   about 15 km a single `H = 8.5 km` exponential is **thinner** than reality (8 % low at 11 km),
   above that it is far **thicker** (1.31x at 20 km, 2.09x at 32 km, 3.33x at 50 km, 4.01x at
   71 km, 17.0x at 100 km), and in orbit it collapsed to nothing (3.4x too thin at 200 km, nine
   orders of magnitude at 400 km). So the launch drag line only moved 16 % (18.3 → 15.3 m/s) —
   the low-altitude deficit and the high-altitude excess partly cancel — while the *orbit* is where
   the upgrade lands: 200 km went from `7.40e-11` to `2.54e-10 kg/m³` and 400 km from `4.47e-21` to
   `4.63e-12`, which is the difference between `enable_drag` being dead code in LEO and being a real
   force. The engine had **two** perturbation paths (the force injection behind
   `OrbitIntegration::RapierForce` and the explicit/Verlet/Yoshida integrator); this upgrade had to
   move both, and a guard test now fails if they stop sharing one density entry point. One subtlety
   worth knowing: the eight analytic layer bases are *geopotential* altitudes, so comparing them
   against published densities quoted at the same *geometric* height shows a 0.2–12 % disagreement
   that is a unit convention, not a model error.

### Turning it into an experiment

Add a fourth stage and see how much the payload grows for the same 10.19 km/s of ideal Δv; or
raise the target apogee to 400 km and watch the stage-3 residual propellant shrink toward zero;
or set `enable_drag = 0` and confirm the ledger loses exactly the 15.3 m/s drag line while the
orbit barely moves — then raise the target orbit to 300 km and watch that stop being true.

## Worked project: a dust-cloud spectrum bench


Everything above glued into something that runs: one JVM program (`DustLab.java`) drives an SPH dust cloud for 600 steps under **~100k forces per step**, turns the **GPU pipeline** on, and integrates a scattering spectrum along one line of sight every 20 frames. All three pieces go through JNI — the particle pipeline and the Tyndall spectral entries are exactly the JNI mirror added in this round (`fluid*` / `particlePipeline*` / `tyndall*`, 48 entries, guarded by `crates/mps-test/src/jni/jni_pipeline_surface.rs`).

```text
dust_lab/
  src/org/polaris2023/mps/MPSNative.java    native declarations (the class name must be exactly this)
  src/org/polaris2023/mps/DustLab.java      the program
```

```powershell
cargo build --release -p mps-jni                        # the host library is always pure CPU
cargo build --release -p mps-gpu -p mps-wgpu -p mps-cuda -p mps-cann -p mps-opencl  # the backends; put them next to it
javac -d out src/org/polaris2023/mps/*.java
java -cp out org.polaris2023.mps.DustLab "$PWD/target/release/libmps.so"
```

### 1. Scene: one world + one SPH pool + four force fields

```java
long world = worldCreate(0, -9.81, 0);

int fluid = (int) fluidCreate(world, 0, -9.81, 0,
        0.25,            // smoothing radius h
        2000.0,          // equation-of-state stiffness k
        1000.0,          // rest density
        0.01,            // viscosity
        0.02);           // surface tension
if (fluid < 0) throw new IllegalStateException("fluidCreate: " + abiLastErrorCode());

// 100k particles: an 80 x 80 x 16 block, 1 g each (built once, not per frame)
for (int i = 0; i < 80; i++)
    for (int j = 0; j < 80; j++)
        for (int k = 0; k < 16; k++)
            fluidAddParticle(world, fluid,
                    i * 0.1, 5.0 + k * 0.1, j * 0.1,
                    0, 0, 0, 1.0e-3);

// Force fields: one call each, applied to the whole pool, no per-particle loop
fluidForceFieldAddUniform(world, fluid, 0, -9.81, 0, 1);
fluidForceFieldAddWind(world, fluid, 6, 0, 0, 0.5, 1);
fluidForceFieldAddPointGravity(world, fluid, 4, 5, 4, 2.0, 0.5, 1);
fluidForceFieldAddVortex(world, fluid, 4, 5, 4, 0, 1, 0, 1.5, 1);
```

Each `fluidForceFieldAdd*` returns a `long` field id (`-1` on failure), managed later with `fluidForceFieldSetMask` / `fluidForceFieldRemove` / `fluidForceFieldCount`; a `persistent = 0` field lives one step.

### 2. Huge force volume: the force queue (host-side shared memory)

The force queue is the real answer for "a huge number": Java is the sole producer writing N forces into one block of memory, and Rust consumes the whole batch in one call.

```java
private static final int  QUEUE_CAP    = 1 << 16;   // must be a power of two, capped at 1 << 20
private static final int  QUEUE_STRIDE = 7;         // body_id + force(3) + torque(3)
private static final long Q_HEADER  = 64;           // capacity@0 head@8 tail@16 gen@24 stride@32 flags@36
private static final long Q_BITMAP  = ((QUEUE_CAP + 63) / 64) * 8;
private static final long Q_PAYLOAD = Q_HEADER + Q_BITMAP;
private static final VarHandle LONG = ValueLayout.JAVA_LONG.varHandle();

MemorySegment queue = arena.allocate(Q_PAYLOAD + (long) QUEUE_CAP * QUEUE_STRIDE * 8, 64);
queue.set(ValueLayout.JAVA_LONG, 0, QUEUE_CAP);      // capacity: a power of two, Rust derives the mask from it
queue.set(ValueLayout.JAVA_INT, 32, QUEUE_STRIDE);   // stride: 6 or 7
```

Each frame, fill and publish:

```java
long head = (long) LONG.getAcquire(queue, 8L);
for (int s = 0; s < QUEUE_CAP; s++) {
    int  idx  = (int) ((head + s) & (QUEUE_CAP - 1));
    long slot = Q_PAYLOAD + (long) idx * QUEUE_STRIDE * 8;

    // The slot is an f64 array: the handle is written as a number (Rust casts slot[0] to u64), never bit-wise
    queue.set(ValueLayout.JAVA_DOUBLE, slot,      (double) handles[s]);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 8,  fx);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 16, fy);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 24, fz);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 32, tx);   // torque is omitted when stride = 6
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 40, ty);
    queue.set(ValueLayout.JAVA_DOUBLE, slot + 48, tz);

    long word = Q_HEADER + ((long) idx >>> 6) * 8;       // bitmap: one bit per slot
    LONG.setRelease(queue, word, (long) LONG.get(queue, word) | (1L << (idx & 63)));
}
LONG.setRelease(queue, 8L, head + QUEUE_CAP);            // publish head

rigidBodyConsumeForceQueue(world, queue.address());       // consume and clear the bits, before worldStep
worldStep(world, 1.0 / 60.0);
```

Hard rules of the queue: `capacity` must be a power of two and `<= 1 << 20`; `stride` is only 6 or 7; any `NaN/Inf` in a payload (the body id included) fails the **whole call** with `ERR_INVALID_ARGUMENT`; `flags` bit 0 pauses consumption; the producer must never let `head - tail > capacity` while Rust is consuming.

### 3. Turning the GPU on

```java
fluidSetStackMode(world, fluid, 1);                       // per-cell: the GPU-friendly stack layout
fluidSetStepOptions(world, fluid, 1, 1, 1, 0);            // SIMD / parallel / do not skip the non-finite sweep
fluidSetPipelineLimits(world, fluid,
        200_000 /* particle cap */, 256 /* cells per axis */, 1 << 20 /* cell cap */, 1 << 22 /* pair cap */);

fluidSetGpuMode(world, fluid, 0);                         // 0 = AUTO: probe a device on the next step
fluidSetGpuThreshold(world, fluid, 4096);                 // below 4096 particles stay on the CPU (default 512)
fluidSetGpuAdapterPolicy(world, fluid, 0, 1, 1);          // no software adapters / reject virtual GPUs / allow f32 devices on f64 data

fluidStep(world, fluid, 1.0 / 60.0);

// Did it really run on a GPU? Read the report instead of guessing (FluidBackendReport, 16 bytes)
MemorySegment backend = arena.allocate(16);
if (fluidGetBackend(world, fluid, backend.address())) {
    int     code      = backend.get(ValueLayout.JAVA_INT, 0);
    boolean onGpu     = backend.get(ValueLayout.JAVA_BYTE, 4) != 0;
    int     reason    = backend.get(ValueLayout.JAVA_INT, 8);
    boolean hasDevice = backend.get(ValueLayout.JAVA_BYTE, 12) != 0;
    System.out.printf("backend=%d gpu=%b reason=%d device=%b%n", code, onGpu, reason, hasDevice);
}
```

`reason` is *why* the GPU was not used — never swallow it:

| Code | Meaning |
| --- | --- |
| 0 | No fallback reason was recorded. The CPU also reports 0 before the first step. Check `gpu` after stepping to confirm device execution. |
| 1 | Explicitly disabled (`fluidDisableGpu` / `worldDisableFluidGpu` / `particlePipelineDisableGpuGlobally`) |
| 2 | Reserved: built without GPU support (no longer produced) |
| 3 | No usable adapter |
| 4 | Reserved: unsupported platform (no longer produced) |
| 5 | Precision mismatch (f64 data, f32-only device) |
| 6 | Initialisation failed |
| 7 | Device lost |
| 8 | Particle count below the threshold |
| 9 | Per-step budget exceeded (`max_pairs` / `max_particles`) |
| 10 | **No GPU library loaded** (missing, unloadable, or an ABI version mismatch) |
| 11 | A GPU library is loaded but this backend cannot run here (no driver, no CUDA runtime) |

The GPU itself is a loadable library, not a build-time feature: `mps` links no
graphics stack at all. `mps-gpu` is the dispatcher, and it opens one of four
backends on demand — `mps-cann` (Huawei Ascend NPU through CANN/AscendCL),
`mps-cuda` (NVIDIA), `mps-wgpu` (Vulkan / DX12 / Metal / GL through wgpu) and
`mps-opencl` (Kirin and Maleoon GPUs, and any other OpenCL 1.2+ device) — in that
order, from the directory next to the engine or from `MPS_GPU_LIB`. `MPS_GPU_BACKEND`
reorders or restricts them, and an explicit selection never falls back to another
backend. Put the libraries there and a step can use the device; leave them out and
every step stays on the CPU with `reason = 10` — the same binary, no rebuild. A JVM that keeps the libraries
somewhere else registers them with `gpuRegisterLibrary(path)` (or
`gpuRegisterLibraryBytes(bytes, name)`), and `gpuCopyBackendName` says which one
won. The reasons above are the whole point of the design: "not compiled in" is no
longer an answer, so a missing library has to name itself.

**The latches are one-way**: once `fluidDisableGpu` (one pool), `worldDisableFluidGpu` (one world), `particlePipelineDisableGpuGlobally` (process) or the `RAPIER_GPU=off` environment variable fires, asking for `fluidSetGpuMode(world, fluid, 0)` again is refused with `ERR_UNSUPPORTED`. The soft-body pipeline has the same semantics: `softPipelineSetGpuMode` / `softPipelineSetGpuThreshold`, environment variable `RAPIER_SOFT_GPU`.

The Linux CI runner has no adapter, so `--all-features` only covers the "no device" branch there: `reason = 3` (or `10` when no library is shipped with the test binary) is the **expected conclusion**, not a regression.

### 4. Main loop: forces + stepping + spectrum

```java
MemorySegment rgb = arena.allocate(24);                   // three f64: r / g / b

for (int f = 0; f < 600; f++) {
    pushForceBatch(queue, handles);                       // the write + publish loop from step 2
    rigidBodyConsumeForceQueue(world, queue.address());
    worldStep(world, 1.0 / 60.0);                         // rigid bodies
    fluidStep(world, fluid, 1.0 / 60.0);                   // particle cloud (force fields apply here)

    if (f % 20 != 0) continue;

    boolean ok = tyndallSpectralFullFromWorld(world,
            0 /* TYNDALL_SOURCE_FLUID */, fluid,          // read the particles straight out of the world
            0, 8, -6,                                     // ray origin
            0, -0.35, 1,                                  // ray direction
            12.0,                                         // ray length
            0.25,                                         // smoothing radius, match the SPH h
            0.9, 2.2, 5.4,                                // sigma_sca r/g/b - stronger at blue = bluish smoke
            1.0, 2.5, 6.0,                                // sigma_ext r/g/b
            0.6,                                          // Henyey-Greenstein anisotropy g
            1.0, 1.0, 1.0,                                // light rgb
            32,                                           // samples per segment
            3,                                            // multiple-scattering orders; 1 = single scattering
            0.5,                                          // geometric_factor
            rgb.address(), rgb.address() + 8, rgb.address() + 16);

    if (ok) {
        System.out.printf("frame %3d  rgb %.4f %.4f %.4f%n", f,
                rgb.get(ValueLayout.JAVA_DOUBLE, 0),
                rgb.get(ValueLayout.JAVA_DOUBLE, 8),
                rgb.get(ValueLayout.JAVA_DOUBLE, 16));
    }
}
```

Order matters: **`fluidStep` first, then scatter**, or you integrate last frame's cloud. `tyndallSourceAbiVersion()` is currently 2 — read it before trusting the parameter list. For single scattering only, `tyndallSpectralFromWorld` is the same call with `orders = 1`; the scalar form is `tyndallInscatterFromWorld` (the accelerated variant `tyndallInscatterFromWorldAccelerated` is bit-identical).

### 5. A real spectrum curve (Rust side)

The JNI Tyndall entries give three channels plus multiple scattering; for a "wavelength -> cross-section" curve, use the formula layer:

```rust
use mps_formula::tyndall_spectral::{mie_spectral_samples, spectral_samples_to_rgb};

// 120 nm dust, refractive index 1.33 + 0.001i, 81 samples across 380-780 nm
let samples = mie_spectral_samples(120e-9, 1.33, 0.001, 81).expect("valid Mie parameters");
// samples: Vec<(lambda_nm, sigma_sca, sigma_ext)>, ascending

let spectrum: Vec<(f64, f64)> = samples.iter().map(|&(l, s, _)| (l, s)).collect();
print_spectrum(&spectrum);                        // your plot / dump

if let Some(rgb) = spectral_samples_to_rgb(&spectrum) {
    // linear sRGB, normalised by the y-bar integral: a flat spectrum is unit radiance
    println!("chromaticity ~= ({:.3}, {:.3}, {:.3})", rgb.r, rgb.g, rgb.b);
}
```

That curve is also why step 4 weights `sigma_sca` towards blue: `sigma ~ lambda^-n`, so short wavelengths scatter harder — thick media go blue, backlit ones go red. For a stronger "thick media redden" effect raise `orders` from 3 to 5-8; the cost grows linearly.

### 6. The four traps in this project

- **A force lives one step**: `rigidBodyConsumeForceQueue` must run before `worldStep`; a force written for the next frame is simply gone.
- **The queue is shared memory, not a message queue**: power-of-two capacity, `stride` 6 or 7, f64 slots so the handle is written as a number, one bad value fails the whole batch, and `head - tail` must not exceed the capacity.
- **The GPU switch is a permission, not a guarantee**: `AUTO` only allows a probe; the answer is `reason`. A closed latch lasts until the process restarts.
- **The spectrum reads the world's particles**: `TYNDALL_SOURCE_FLUID` plus the fluid id, after the step; an empty cloud reports an error instead of returning zero radiance.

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
