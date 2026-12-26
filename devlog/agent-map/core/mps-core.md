# mps-core — the general world and the `mps_*` C ABI

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-formula](../formula/mps-formula.md), [mps-arena](../arena/mps-arena.md), [mps-jni](../host/mps-jni.md)

**Owns** the rapier-typed general physics world and every `mps_*` entry: 79k lines, 91 files, 1,162 C
exports; [rigid_body.h](../../../crates/mps-core/include/rigid_body.h) is 17,023 lines. **Depends on**
formula, arena, mode-abi, `rapier3d-f64`.

**Entry** [rapier/mod.rs](../../../crates/mps-core/src/rapier/mod.rs) — 89 modules; that file *is* the
module map. It also re-exports ~25 formula modules, which is why those names appear in both crates.

## Where things are

| group | modules |
| --- | --- |
| world, bodies, colliders, handles | [world.rs](../../../crates/mps-core/src/rapier/world.rs), `rigid_body.rs`, `collider.rs`, `registry.rs`, `bounds.rs`, `compat.rs` |
| queries and spatial index | [query.rs](../../../crates/mps-core/src/rapier/query.rs), `rtree.rs`, `crbtree.rs`, `dop.rs`, `body_spatial_index.rs` |
| events (collision, contact force, sensor) | [events.rs](../../../crates/mps-core/src/rapier/events.rs), `sensor.rs` |
| constraints and characters | [joints.rs](../../../crates/mps-core/src/rapier/joints.rs), `articulation.rs`, `character_body.rs`, `controller.rs` |
| vehicles, ropes, cloth, hair | `vehicle.rs`, `tire_model.rs`, `servo_body.rs`, `rope.rs`, `rope_knot.rs`, `cloth.rs`, `hair.rs` |
| soft bodies | [soft_body.rs](../../../crates/mps-core/src/rapier/soft_body.rs), `soft_data.rs`, `soft_pipeline.rs`, `soft_upstream.rs` |
| particles, fluid, granular, molecular | `particle_pipeline.rs`, `fluid.rs`, `fluid_sph.rs`, `granular.rs`, `molecular.rs`, `neural.rs` |
| chemistry vessel templates | `chem_vessel.rs` — Rust-only geometry/capacity templates; no `mps_*` entry yet |
| electromechanical bridge | `circuit_motor.rs` — DC armature current, battery/gearbox/thermal state + torque applied to a rigid body; `motor_circuit_*` C ABI and JNI mirror |
| destruction and hazards | `fracture.rs`, `fracture_mesh.rs`, `disasters.rs`, `volcano.rs`, `tyndall_scene.rs`, `terrain_gravity.rs` |
| voxel and terrain | `voxel.rs`, `minecraft.rs` |
| physics adapters over formula | `aerodynamics.rs`, `balloon.rs`, `spaceflight.rs`, `cross_validate.rs`, `emag.rs`, `matmech.rs`, `nucphys.rs`, `plasma_ffi.rs`, `qphys.rs`, `rel.rs`, `thermo.rs`, `astrocalc.rs`, `acoustics_ffi.rs`, `trajectory.rs` |
| data plane | [shared_arena/mod.rs](../../../crates/mps-core/src/rapier/shared_arena/mod.rs) (+ `payload.rs`), [ingress.rs](../../../crates/mps-core/src/rapier/ingress.rs), `gpu.rs` |
| FFI plumbing | [ffi/mod.rs](../../../crates/mps-core/src/rapier/ffi/mod.rs) (`ffi_scalar`), `ffi/force_queue.rs`, [error.rs](../../../crates/mps-core/src/rapier/error.rs) |

Files big enough to grep instead of read: `soft_body.rs` (6,079), `world.rs` (3,874), `events.rs`
(3,507), `collider.rs` (2,598), `rigid_body.rs` (2,120), `voxel.rs` (2,118), `soft_pipeline.rs`
(2,117), `soft_data.rs` (2,106).

## Don't break

- Every entry is `#[unsafe(no_mangle)] pub extern "C"` and its whole body sits in `ffi_guard`
  (`ffi_scalar` for the ~180 scalar helpers). Panics must unwind.
- A new **type** must be added to `[export] include` in
  [cbindgen.toml](../../../crates/mps-core/cbindgen.toml) or the header silently omits it; `[export]
  exclude` keeps Rust-only types out. Functions are exported automatically.
- A **feature-gated** export must be published in two places that are cross-checked: `after_includes`
  in the cbindgen file and `FEATURE_GATED` in
  [mps-test/build.rs](../../../crates/mps-test/build.rs).
- No solver type crosses the ABI; handles stay opaque.

## Prove it

`crates/mps-test/src/rapier/` — 83 files, the largest mirror — plus the link-time symbol guard in
[mps-test/build.rs](../../../crates/mps-test/build.rs). See [mps-test](../test/mps-test.md).

## Change it

1. Add the entry in the owning `rapier/<domain>.rs`; validate pointers and lengths before the first read.
2. Wrap the body in `ffi_guard`; report codes through [error.rs](../../../crates/mps-core/src/rapier/error.rs).
3. New type → cbindgen `[export] include`. New feature-gated export → the two lists above.
4. Add the JNI mirror ([mps-jni](../host/mps-jni.md)) and a mirror test.
5. `cargo run -p xtask -- verify` (`headers`, `headers-cc`, `abi-audit` are the steps that catch this).
