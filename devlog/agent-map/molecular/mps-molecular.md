# mps-molecular — particle evolution coupled to rigid bodies

**Index** [agent-map.md](../../agent-map.md) · **neighbours** [mps-formula](../formula/mps-formula.md), [mps-core](../core/mps-core.md), [mps-test](../test/mps-test.md)

**Owns** the time evolution of molecular point particles: Lennard-Jones and
Coulomb pair forces, a symplectic Euler step, Berendsen temperature control and
spring-damper links that exchange reaction forces with rigid bodies.

**Entry** [lib.rs](../../../crates/mps-molecular/src/lib.rs). **Depends on**
`mps-formula`; the default `rigid-body` feature also depends on `mps-core` for
the optional world adapter. **Never** owns a rigid-body world or creates C ABI
exports.

## Where things are

| topic | path |
| --- | --- |
| public surface and feature gate | [lib.rs](../../../crates/mps-molecular/src/lib.rs) |
| particles and force-field parameters | [particle.rs](../../../crates/mps-molecular/src/particle.rs) |
| pair forces, integrator, thermostat | [system.rs](../../../crates/mps-molecular/src/system.rs) |
| `RigidBodyAccess` trait and `BodyLink` | [coupling.rs](../../../crates/mps-molecular/src/coupling.rs) |
| `mps-core` world adapter | [core_coupling.rs](../../../crates/mps-molecular/src/core_coupling.rs) |
| mirror tests | [mps-test molecular](../../../crates/mps-test/src/molecular/system.rs) |
| runnable coupling demo | [example](../../../crates/mps-test/examples/molecular_rigid_body_demo.rs) |

## Don't break

- No `#[cfg(test)]` in this crate; tests belong to the `mps-test` mirror under
  the `molecular` feature.
- The molecular layer must stay usable without a rigid-body world:
  `--no-default-features` removes the `mps-core` adapter. The coupling API is
  the `RigidBodyAccess` trait, not a Rapier type.
- The adapter uses the `mps-core` error slot while reading a body; do not call
  it from a context that expects that slot to remain untouched.
- `step_coupled` validates every link before writing any body reaction; keep
  that ordering so a rejected link cannot leave a half-applied force.
- The integrator is deterministic; do not add an implicit random thermostat
  without a seed/transition contract.

## Prove it

`cargo test -p mps-test --lib molecular::system` and
`cargo run -p mps-test --example molecular_rigid_body_demo`; the demo prints the
particle/body pair moving with opposite momentum.

## Change it

1. Edit the owning module; keep all per-particle validation in `Particle`.
2. Add the mirror case under `crates/mps-test/src/molecular/`; the `molecular`
   feature already enables `core` for the real adapter.
3. Run `cargo run -p xtask -- dump-metrics` and `... -- readme-metrics` when the
   test count moves, then the full `xtask verify` gate.
