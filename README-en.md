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
| Tests (`mps-test`, mirroring every crate) | 2115 |
| `mps-formula` submodules (disciplines + scientists) / public functions | 147 / 938 |
| `mps-core` C exports (`pub extern "C"`) | 1097 |
| `mps-cosmos` C exports (`cosmos_*`) | 121 |
| `mps-formula` C exports | 163 |
| JNI entries (`MPSNative` methods) | 828 |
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
//   96 cmd_ring_offset, 124 cmd_rejected, 128 onward is body_slots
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
        int r = cosmosWorldStep(world, 1.0);           // 0 = fine; negative = this step was skipped
        if (r != 0) { System.out.println("step " + i + " skipped (" + r + ")"); break; }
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

The step return codes carry meaning: `0` success, `-3` dt <= 0, `-4` dt above the 10 s cap, `i32::MIN` the panic fallback sentinel (the error slot already holds `ERR_INTERNAL`). `cosmos_hill_radius_for` is still C-ABI only (no JNI entry yet); compute Hill spheres from C for now.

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

- **`world_step` has no return value**: a rejected step is only visible in the error slot. `mps-core` requires `0 < dt <= 1 s`; `mps-cosmos` allows `0 < dt <= 10 s`.
- **The `cosmos` central body is assumed to sit at the world origin**: drag, solar radiation pressure and the post-Newtonian term all build on that; the Sun direction is supplied separately through `cosmos_world_set_sun_position`.
- **Handles do not cross worlds**: a handle is checked against a live table, so a handle minted by another world is refused instead of reading freed memory; the arena uses **indices**, not handles.
- **Two id spaces — do not mix them**: rigid bodies and colliders use handles (u64); character bodies, vehicles, trigger zones, fracture bodies, soft bodies and fluids use dense ids (int). Passing a handle where an id is expected only yields `ERR_NOT_FOUND`.
- **`shape_type` is an integer code**: `0` Ball(a = radius), `1` Cuboid(a,b,c = half-extents), `2` CapsuleY(a = half-height, b = radius), `3/4` CapsuleX/Z, `5` Cylinder, `6` RoundCylinder, `7` Cone, `8` RoundCone, `9` RoundCuboid (the fourth argument is the border radius).
- **Quaternions**: an all-zero quaternion in `SetPose` is the "keep the current rotation" sentinel; a non-unit quaternion or a non-finite argument is rejected, never silently normalised.
- **Event rings must be initialised first**: draining without `worldInit*EventRing` returns 0 events, and that is not an error.
- **Default features are empty**: `anvilkit-bridge` / `relative-force` / `gpu` symbols are absent from the default library, so code compiles and then fails at load — that is what the `headers` / `headers-cc` steps exist for.
- **Do not hand-edit generated files**: `include/*.h` and `crates/mps-web/src/metrics.rs` are regenerated and diffed by `verify`.
- **Archive paths must be absolute**, and an unreadable archive is refused explicitly instead of becoming a plausible-looking empty world.
## Worked project: a dust-cloud spectrum bench

Everything above glued into something that runs: one JVM program (`DustLab.java`) drives an SPH dust cloud for 600 steps under **~100k forces per step**, turns the **GPU pipeline** on, and integrates a scattering spectrum along one line of sight every 20 frames. All three pieces go through JNI — the particle pipeline and the Tyndall spectral entries are exactly the JNI mirror added in this round (`fluid*` / `particlePipeline*` / `tyndall*`, 48 entries, guarded by `crates/mps-test/src/jni/jni_pipeline_surface.rs`).

```text
dust_lab/
  src/org/polaris2023/mps/MPSNative.java    native declarations (the class name must be exactly this)
  src/org/polaris2023/mps/DustLab.java      the program
```

```powershell
cargo build --release -p mps-jni --features gpu     # the GPU backend comes with the feature; without it you get pure CPU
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
| 0 | It really ran on the GPU |
| 1 | Explicitly disabled (`fluidDisableGpu` / `worldDisableFluidGpu` / `particlePipelineDisableGpuGlobally`) |
| 2 | Built without the `gpu` feature |
| 3 | No usable adapter |
| 4 | Unsupported platform |
| 5 | Precision mismatch (f64 data, f32-only device) |
| 6 | Initialisation failed |
| 7 | Device lost |
| 8 | Particle count below the threshold |
| 9 | Per-step budget exceeded (`max_pairs` / `max_particles`) |

**The latches are one-way**: once `fluidDisableGpu` (one pool), `worldDisableFluidGpu` (one world), `particlePipelineDisableGpuGlobally` (process) or the `RAPIER_GPU=off` environment variable fires, asking for `fluidSetGpuMode(world, fluid, 0)` again is refused with `ERR_UNSUPPORTED`. The soft-body pipeline has the same semantics: `softPipelineSetGpuMode` / `softPipelineSetGpuThreshold`, environment variable `RAPIER_SOFT_GPU`.

The Linux CI runner has no adapter, so `--all-features` only covers the "no device" branch there: `reason = 3` is the **expected conclusion**, not a regression.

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
- The particle pipeline and the Tyndall spectral surface now have a JNI mirror (48 entries; the guard tests cover the dense-id contract, force-field registration, the GPU policy and backend report, SoA read-back and the scattering read-out). Shard-parallel `world_step`, whether the pose mirror becomes the default read path, and a JNI entry for `cosmos_hill_radius_for` are still unchecked in `devlog/POA.md`.