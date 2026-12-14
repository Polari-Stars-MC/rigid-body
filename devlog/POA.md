# Ideas

- [ ] Preserve later perturbations in the explicit integrator when the drag center cannot be located.
- [x] Compute the full zonal gravity gradient and check it against analytic J2, J3 and polar cases.
- [x] Skip atmospheric drag when the central frame cannot be resolved and verify that gravity and solar pressure still reach the body.
- Keep unsupported cases explicit instead of returning plausible placeholder values.
- Define compatibility policies before changing published ABIs, generated headers, or archive formats.
- Keep tests in the `mps-test` mirror; do not add `#[cfg(test)]` to production crates.

# Decisions recorded (not todos)

Settled decisions and standing records, moved out of the plan lists so that a
`- [ ]` item means "still open". The text is unchanged; only the checkbox was
dropped and the entry moved here.

- y104 decide whether the mirror becomes the default read path (changes
  read-after-write semantics to "last completed step").
- Decide the feature-gated ABI contract: default stubs, feature-specific headers, or an explicit union-header contract.
- Decide the legacy comment-language policy, then add a non-blocking counter; do not mix bulk translation with behavior changes.
- h408 what cannot be verified here: no Ascend hardware, no CANN toolkit and
  no Ascend C compiler exist on this machine, so the `mps-cann` kernels have
  never been compiled and only the "backend unavailable" path is exercised.
  OpenCL may or may not have a loader here, and no Huawei device does. The
  parity numbers for both backends (fluid `1e-4` relative, rigid `2e-3`, soft
  bit-identical when no device ran) need hardware; the exact steps are in the
  devlog entry for this round.
- The feature-gated ABI contract (28 header declarations behind `relative-force` /
  `anvilkit-bridge`, both non-default) is still the open decision at `:394`.
- Not taken, pending: `world_update_body_poses_behind` (lock-free rayon pose streaming).
  It needs `parallel::write_body_poses`, which we also do not have, so it is its own
  round (batch B).
- Deliberately unmerged: everything `shared_arena`-related, including their double
  buffer. Their side deletes the arena and adds two `read`/`write` bridge regions; ours
  extends the arena (command protocol v3, 1 GiB segments up to 1 TiB, collider slots,
  per-slot seqlock, ~1200 lines of tests, and the launch test's thrust injection).
  Their replacement is not ready either: nothing writes a record into the regions, there
  is no generation/epoch, `ensure_layout` is never called and the trailer ring has no
  reader. Two capabilities their design would have given us are worth stealing later,
  on our own mechanism: publishing **joint** slots (we publish body and collider slots
  only) and a **frame generation** so a reader can get one consistent frame across
  slots instead of a per-slot seqlock.
- Where to record that the branch's `radio_buffers_accept_documented_seventeen_field_layout`
  test is wrong on its own terms (17 f64 for an entry that reads 18 and a `RadioNode`
  carrying `rx_beam_angle`). No action for us; it is evidence the branch is behind.
- a726 their branch still has no command ring, no event ring, no force report and a 256 MiB
  ceiling. If any of those is ever wanted there, it has to come from our side, not theirs.
- f006 the `main` bodies are still hand-written and stay that way. A future reader should not
  read "generated Java" as "the fixtures are generated": only the declarations are, and the
  scenarios are programs that exercise them.
- h008 **not exported, deliberately**: the stability layer (`linearize`,
  `longitudinal_modes`, `longitudinal_submatrix`, `power_iteration`). Its 6x6 `A` is
  only partly a derivative set — the angular channels are identically zero because
  the dynamics model does not read `angvel`, and the moment channel is not
  linearized — so publishing it as a Jacobian would be a claim the layer does not
  support. It needs the dynamics model to consume angular state first.
- h009 **not exported, deliberately**: a propellant / mass-flow / specific-impulse
  surface, because this layer has none. It is a rotorcraft aerodynamics model: the
  mass is a Rapier body property that no flight step changes (pinned by a test), and
  the Tsiolkovsky equation lives in `mps_formula::spaceflight` with no consumer in
  `crate::flight`.
- i007 no cold region was added: the cosmos body record already carries pose, velocity, angular
  velocity, body type, sleeping, user data, the sector and domain blocks, and nothing in the
  per-frame path needs a field it lacks. Revisit only if a field is actually starved.

# World access model (2026-12-04)

Goal: stop paying a whole-frame lock for a single-body write, and make concurrent
writers safe by construction rather than by luck.

- [x] x101 the gate lives inline in `WorldHandle`; the live-world registry is a
      lock-free address table, so a call no longer pays two global read locks,
      two hash lookups and two `Arc` refcount round trips.
- [x] x102 `world_destroy` clears an `alive` bit under the exclusive side, so a
      waiter that lost the race backs out instead of touching freed state.
- [x] x103 opt-in step-end pose mirror (`world_mirror_enable` /
      `world_body_pose_mirror` / `world_mirror_tick` / `world_mirror_stats`):
      seqlock-published poses readable without the gate, 64 B per body.
- [x] x104 access-set scheduler (`rapier::schedule`): jobs declare
      `Access { reads, writes }`, disjoint ones run on the rayon pool, conflicts
      defer to the next wave, a stalled wave falls back to serial.
- [x] y101 route the end-of-step sinks (spatial index, mirror publish, arena
      flush) through the scheduler as its first real users.
- [x] y102 (partial) lock-free force ingress (`rapier::ingress`): the two hottest
      write entries queue a command instead of taking the gate, drained by
      `world_step` before the force laws. Remaining: the other write families.
- [x] y103a body shards in the access set: `Access::write_body_shards` /
      `read_body_shards` plus shard-mask claiming in `AccessTable`, so two
      disjoint shard writers are held at the same time. Default stays
      `ALL_BODY_SHARDS`, so every existing job is unchanged.
- [x] y103b split-view API in the vendored `rapier/` submodule:
      `Arena::shards_mut` / `RigidBodySet::shards_mut` return one disjoint
      `ArenaShard` per task, built with `split_at_mut`.
- [ ] y103c wire `world_step`'s per-body loops (force reset, proxy
      synchronisation) onto shard jobs. Requires the rapier commit to be pushed
      and the submodule pointer bumped first: the main repository only records
      the pointer, so committing code that calls `shards_mut` before that move
      would leave the committed tree unbuildable.
- [ ] y105 turn re-entrant FFI calls into nested jobs so the aliasing on the
      `world_mut` escape hatch disappears (~40 in-crate call sites).

# Deleting the world gate (2026-12-07)

Decision on the table: remove `WorldGate` outright instead of shrinking its use.
The term "stack" below is `rapier::schedule` — the push-stack, wave-drained job
scheduler that already replaces the frame lock for the end-of-step sinks.

## Inventory at HEAD 63f2530

- Acquisition sites: 3. `ffi/types.rs:410` (shared), `:453` (exclusive),
  `:565` (`world_destroy`). Everything else funnels through them.
- Call sites that depend on the gate: 521. `world_ref` 166, `world_mut` 355,
  `world_handle_unlocked` 6. Largest write families by site count: `soft_body`
  86, `events` 55, `world` 49, `soft_pipeline` 33, `rigid_body` 30,
  `particle_pipeline` 29, `collider` 23, `character_body` 20.
- Re-entrancy escape hatch: thread-local `HELD_WORLDS` (`types.rs:283`) with two
  raw `&mut *ptr` derivations (`:441`, `:459`). The gate is what makes those
  derivations sound, so it cannot go before this does.
- Re-entrancy inventory, measured 2026-12-07 over all 1410 `extern "C"`
  definitions (617 of 1406 distinct names take the gate, directly or by
  forwarding) plus all 1851 functions in `mps-core`: **13** sites act while the
  gate is already held and then call a gate-taking entry — the earlier "~40"
  estimate was wrong, and the first pass that saw only 11 missed the
  helper-function class. Of the 13, 11 are `extern "C"` entries and 2 are
  `pub(crate)` helpers (`anvilkit::spawn_soft_body`,
  `fracture_mesh::trigger_fracture_mesh`). Only 24 functions in the whole crate
  take a `&WorldHandle` / `&mut WorldHandle`, so that class is exhaustively
  covered. The full list lives in the p301 item below.
- The other 114 gate-to-gate edges are pure forwarders (`*_flag` / `*_out` shims)
  that never acquire the gate themselves, so they are not re-entrancy at all.
- The remaining re-entrancy is **runtime only**: an event / hook / pair-filter
  callback fired inside `pipeline.step`, on the physics thread that already holds
  the exclusive side. `events.rs:17-33` documents that such a callback must not
  call a gate-taking entry; `HELD_WORLDS` silently tolerates the violation, which
  converts a documented contract breach into aliasing UB instead of an error.
- Quiescence for `world_destroy` comes from the `alive` bit written under the
  exclusive side (`types.rs:565-584`). Deleting the gate deletes the only point
  at which a drop is provably unobserved.
- Lock-free surface that already exists: `mirror` (seqlock poses),
  `ingress` (force/torque queue, one producer site), shared arena flushes, the
  address-table registry.

## Soundness gate (must be satisfied before any deletion)

`WorldHandle::inner` is `Box<PhysicsWorld>` — plain owned state, not
`UnsafeCell`-wrapped, not internally synchronized. Two simultaneous `&mut`, or a
`&` beside a `&mut`, is undefined behaviour regardless of how the provenance was
obtained. A scheduler claim proves disjointness at the *subsystem/shard* level and
is therefore a valid replacement for the gate **only** if the borrow handed to the
job is derived from the claimed region. That is exactly what `y103c` (shard views
from `shards_mut`) exists for. Any entry that still reaches `inner` outside a
claim turns the removal into the `STATUS_HEAP_CORRUPTION` class of defect, this
time by construction.

## Decisions (2026-12-07, human)

- Staged removal p301 → p305, never a single commit that deletes the gate while
  call sites still rely on it.
- Read semantics must stay read-your-writes: the 166 `world_ref` sites get
  per-family claims. Downgrading them to the step-end mirror is **rejected**.
- `x301` (mirror as the default read path) therefore stays an idea, not a plan.
- The `p303` blocker is already gone: the vendored fork's `a40271a6` is
  `origin/master` of the submodule and the main repository already records it as
  the pointer, so `shards_mut` is buildable for every clone.

#Ideas
- x301 lock-free read path as the default: reads answer from the step-end
  snapshot, so read-after-write means "last completed step". (Rejected for the
  166 query sites; kept for the mirror-only entries.)
- x302 epoch/RC reclamation of a world so `world_destroy` needs no quiescence
  point; a hazard-pointer or `Arc` grace period replaces the `alive` bit.

# Plans
Blocking order — each step is a prerequisite of the next; the last line is the
only one that deletes the gate.
- [x] p301 `y105`: no FFI entry may re-enter the gate. Shape (decided with the
      human): the 13 real nesting sites (11 entries + 2 helper-class functions)
      call borrow-taking `*_impl` functions instead of re-entering the FFI, and a
      nested call is **refused** with `ERR_UNSUPPORTED` rather than served by a
      fabricated reference. The thread-local table survives only as a nesting
      *detector*; the two `&mut *ptr` derivations are gone. Callback re-entry is
      therefore an enforced error, which is what `events.rs` always documented.
      No ABI change. Done in `logs/2026-12-07_02-06-24.md`.
      Rejected alternatives: lending a `&PhysicsWorld` at the dispatch boundary
      (unsound — the callback runs while `pipeline.step` holds the `&mut`),
      deferred end-of-step dispatch, and snapshot-served callback reads.
- [x] p301b (new, separate defect): `anvilkit_app_create_constraint` freed the
      joint builder twice — `world_insert_impulse_joint_impl` consumes it with
      `Box::from_raw` and the entry then called `joint_builder_destroy` on the
      same pointer. Fixed in the same commit, with a regression test that dies of
      `STATUS_HEAP_CORRUPTION` when the call is put back.
- [ ] p302 `y102`: remaining write families move to the `ingress` queue (or to
      claims), starting with `soft_body` / `events` / `world`, the three largest.
- [ ] p303 `y103c`: `world_step` per-body loops onto shard jobs. **Requires the
      vendored rapier commit `a40271a6` to be pushed and the submodule pointer
      bumped first** — the main repository only records the pointer, so a tree
      that calls `shards_mut` before that push does not build for anyone else.
- [ ] p304 `x302`: reclamation without the exclusive side.
- [ ] p305 delete `WorldGate`: the 3 acquisition sites, the `alive` bit, and the
      re-entrancy table; `world_ref` / `world_mut` degrade to `check_world` plus a
      claim.

Acceptance for every step: `mps-test` mirror green (no `#[cfg(test)]` in source
crates), every `extern "C"` still behind `ffi_guard`, no published C symbol or
parameter touched, `dump-metrics` re-run if the test count moves.

# Particle pipeline (2026-12-05)

The vendored fork's `dynamics/particle_pipeline` (rapier `e669d9a6`) reached the C
ABI in one batch. Some doors stayed shut because the fork keeps its state private.

- [x] x201 bump the submodule to `e669d9a6`; `FluidWorld::step` runs on the
      pipeline, so every existing `fluid_*` entry gains the SoA cloud, the SIMD
      kernels and the parallel passes without an ABI change.
- [x] x202 `rapier::particle_pipeline`: 33 additive exports for the stack mode,
      step options, limits, the GPU switch with three one-way latches, statistics,
      backend and device reports, SoA read-back and force fields.
- [x] x203 `gpu` feature (`rapier3d/gpu`, wgpu 29) plus the lockfile fix that puts
      `gpu-allocator` on `windows 0.62`, so the DX12 backend compiles again.
- [x] x204 16 mirror tests, green with and without `gpu`.
- [x] x205 JNI entries for the particle pipeline and the Tyndall spectral surface:
      48 new entries across `lifecycle/fluid`, `state/fluid_pipeline`,
      `readback/fluid_pipeline`, `query/tyndall`, `diagnostics/fluid_pipeline`
      plus `fluidStep` and `tyndallSourceAbiVersion`, guarded by
      `mps-test/src/jni/jni_pipeline_surface.rs`. The Java smoke fixture for the
      new surface lands in x209.
- [x] x209 a Java fixture (`crates/mps-test/java/fluid-pipeline/`) that drives the
      particle pipeline and one spectral read-out through `System.load`, so the
      `ci-jni` job proves the new export names, not just their Rust bodies.
      Done: create, a 343-particle cloud, a step, the statistics report (pair, stack, cell,
      lane, kernel and backend fields in their documented ranges), the density column, then
      one `tyndallSpectralFromWorld` scan whose three channels must be finite, non-negative,
      under the unattenuated integral and ordered red > green > blue.
- [ ] x206 a web page covering the switches and the statistics fields.
- [ ] x207 neighbour read-back: needs the fork to publish its pair list, otherwise
      the ABI would have to invent an ordering it cannot guarantee. The SoA
      `neighbors` column is never filled either, so it has no selector.
- [ ] x208 the Linux CI runner has no adapter, so `--all-features` only exercises
      the "no adapter" branch of the GPU path; a hardware runner would cover a real
      dispatch.

# Soft-body pipeline (2026-12-05)

The vendored fork gained `dynamics/soft_pipeline` (rapier `39ddceb9`) and a builder that
can describe a body which is not at rest (`a40271a6`). Our soft bodies already solve
through the fork's `SoftBodySet`, so the pipeline was running every step with its
"nothing enabled" default: the work is to expose it, to gate it, and to stop the adapter
from treating a deformed pose as the rest pose when it rebuilds a mirror.

- [x] x301 bump the submodule to `a40271a6`; the pointer is recorded with the code that
      needs it (`soft_pipeline` and `SoftBodyBuilder::rest_positions`), so the committed
      tree builds.
- [x] x302 `crates/mps-core/src/rapier/soft_pipeline.rs`: the push/pop switch, the strain
      limiter (limit / omega / iterations), the GPU policy with its one-way latches, the
      force-cancellation policy, the per-step budget gate, the statistics / backend /
      device reports, the SoA and edge read-back, and the per-body persistent force
      registries.
- [x] x303 `SoftBody::rest_positions`: the pose the body was created in, kept in sync by
      every particle add/remove, so a rebuild reads its rest lengths, angles and volumes
      from it instead of from wherever the body happens to be.
- [x] x304 `soft_upstream::build` passes `rest_positions`, `edge_rest_lengths` (with the
      authority data's permanent set) and the particle velocities to the fork's builder.
- [x] x305 the soft-body state blob moves to version 3 with the rest pose appended, and a
      version-2 blob still restores (its rest pose is the pose it was saved in).
- [x] x306 `soft_pipeline_set_budget`: a world-level particle/edge cap. A step whose
      authority data exceeds it runs with the passes off and counts the skip, so the cost
      of one step is bounded by configuration rather than by the scene.
- [x] x307 the strain limiter and force cancellation are world-wide switches (the fork's
      policy granularity); per-body opt-in would need a mask in the fork.
- [x] x308 JNI entries and Java fixtures; the C ABI is the only surface, as for the
      particle pipeline.
- [x] x309 the JNI surface leaves its single `lib.rs` (3,858 lines, 783 entries): it is
      split by crate, then by purpose, then by domain, and the crate root re-exports every
      leaf so `mps::<entry>` keeps resolving while the exported symbols stay untouched.

# Shared-arena command protocol v3 (landed 2026-12-06)

One command ring, one numbering, one slot layout, and no silent drops. Before
this change the two arenas disagreed: `mps-core` numbered
`SetPose=2 / SetVelocity=3 / SetRotation=8` with a 32-byte slot
(`cmd@0 u32, body@4 u32, a0..a2@8/16/24`), `mps-cosmos` numbered
`SetVelocity=2 / SetPose=8 / SetRotation=7` with a 40-byte slot
(`cmd@0, body@8, a0..a2@16/24/32`), while the cosmos doc claimed it "matched the
mps-core subset". A host that wrote one arena's commands into the other executed
a different command in silence. On top of that, every command was limited to
three `f64`, so `SetPose` kept the old rotation, `SetRotation` reinterpreted a
quaternion as axis-angle, and `AddForceAtPoint` had to be rejected outright.

Decisions (2026-12-06, all as recommended):

- [x] D-A strict host handshake: `flags@12` bits 16..32 must carry the
      command-protocol version, otherwise the whole batch is rejected as
      `ERR_UNSUPPORTED`. A stale host now fails loudly instead of writing garbage.
- [x] D-B a rejected command never changes the step's return value: `world_step`
      still reports `TRUE` (the step did run) and the rejections are counted in
      the header word at offset 124, readable through
      `world_get_shared_arena_rejected_commands` /
      `cosmos_world_get_shared_arena_rejected_commands`.
- [x] D-C command 8 is the quaternion; the protocol-v2 axis-angle meaning moved to
      command 13, so a v2 writer is rejected with a message naming 13 instead of
      being reinterpreted.
- [x] D-D `SetAngularVelocity` (14) and `ApplyImpulseAtPoint` (15) landed in the
      same version, so there is no second bump.
- [x] D-E the canonical enum stays duplicated (one copy per crate) with
      `mps-test/src/cosmos/arena_protocol_parity.rs` as the guard: `mps-cosmos`
      must not depend on `mps-core`, and `mps-formula` must not carry an arena
      protocol.


## Target wire format (command protocol v3)

Slot = 64 bytes; the first 32 bytes are byte-identical to core v2, so a host that
reads `cmd_slot_stride` from the header keeps working for the vec3 commands:

```text
 0  4  cmd_type   (u32)
 4  4  body_index (u32)
 8  8  a0 (f64)
16  8  a1 (f64)
24  8  a2 (f64)
32  8  a3 (f64)
40  8  a4 (f64)
48  8  a5 (f64)
56  8  a6 (f64)
```

| cmd | name | args | notes |
| --- | --- | --- | --- |
| 0 | AddForce | a0..a2 force (COM) | unchanged |
| 1 | AddTorque | a0..a2 torque | unchanged |
| 2 | SetVelocity | a0..a2 linvel | unchanged number (cosmos 2 was SetPose) |
| 3 | SetPose | a0..a2 pos, a3..a6 quat (x,y,z,w) | all-zero quat = keep rotation (v2 behaviour) |
| 4 | ApplyImpulse | a0..a2 (COM) | unchanged |
| 5 | ApplyTorqueImpulse | a0..a2 | unchanged |
| 6 | WakeUp | - | unchanged |
| 7 | Sleep | - | unchanged |
| 8 | SetRotation | a0..a3 unit quat | v2 core meaning was axis-angle, now a hard error pointing at 13 |
| 9 | SetGravityScale | a0 | unchanged |
| 10 | SetLinearDamping | a0 | unchanged |
| 11 | SetAngularDamping | a0 | unchanged |
| 12 | AddForceAtPoint | a0..a2 force, a3..a5 point (world) | supported again |
| 13 | SetRotationAxisAngle | a0..a2 axis*angle | old core 8 / cosmos 7 semantics, magnitude ~ 0 = identity |
| 14 | SetAngularVelocity | a0..a2 angvel | fills the missing angular-velocity ingress |

Error discipline: unknown `cmd_type`, out-of-range or stale `body_index`, non-finite
arg, non-unit quaternion (except the command-3 "keep" sentinel) and negative damping
all set an error and skip the command; nothing is applied silently. One rejected
command per step is named in the error slot, all of them are counted.

## Phases (each independently buildable, committable and revertible)

- [x] P0 docs only, no ABI change: `shared_arena/mod.rs` header block (the
      `commandSetPose(bodyIndex, x, y, z, qw, qx, qy, qz)` example promised seven
      `f64` that the 32-byte slot could not carry), the `CommandSlot` layout block,
      `world.rs`'s false "rest packed into user_data" comment, cosmos's
      "matches the mps-core subset" claim, `xtask/verify.rs`'s 32-vs-40 note, and
      the dead `docs/cosmos-arena.md` reference in `arena.rs`.
- [x] P1 the breaking version: core slot 32 -> 64 plus `MPS_ARENA_VERSION` 2 -> 3,
      cosmos slot 40 -> 64 with `body_index` moving 8 -> 4 plus `ARENA_VERSION`
      3 -> 4, unified `CommandType`, `mps-ffm::ABI_VERSION` 3 -> 4, one drain shape
      in both crates, `AddForceAtPoint` implemented, `SetPose`/`SetRotation`
      carrying quaternions, and the cross-crate parity guard in `mps-test`.
- [x] P2 error discipline: the reserved header word `u32@124` is now the rejected
      -command counter, `world_get_shared_arena_rejected_commands` and
      `cosmos_world_get_shared_arena_rejected_commands` expose it, and every silent
      path (unknown kind, dead index, non-finite argument, non-unit quaternion,
      negative damping) sets an error code instead.
- [x] P3 additive commands 14 (`SetAngularVelocity`) and 15
      (`ApplyImpulseAtPoint`) landed inside the same version.
- [x] P4 host contract section: the module docs state the slot geometry, the
      handshake, the offsets a host must read from the header and the rejection
      rules; the change record carries the same contract.
- [ ] Residual: JNI entries for the two new counters (the C ABI is the only
      surface today, as for the pipeline exports), and a web page subsection — the
      page is `.rs` + Fluent text, and the repository file-format rule forbids
      editing `.ftl` without an explicit exception.


## Files touched

- `crates/mps-core/src/rapier/shared_arena/{layout,mod,ring}.rs`, `rapier/world.rs`
- `crates/mps-cosmos/src/{arena,world}.rs`
- `crates/mps-ffm/src/lib.rs` (`ABI_VERSION`)
- `crates/mps-test/src/{rapier/shared_arena,cosmos/arena,cosmos/ffi,cosmos/hohmann_transfer_validation,ffm/arena_compat,ffm/version_consistency}.rs`
- generated: `crates/mps-core/include/rigid_body.h`, `crates/mps-cosmos/include/cosmos.h`,
  `crates/mps-web/src/metrics.rs` (via `cargo xtask verify headers` / `dump-metrics`,
  never by hand)

## Risks

- Ring memory doubles: 1e6 commands x 64 B = 64 MiB against the existing 256 MiB
  total cap; the cap already refuses the largest combinations, so the docs and the
  capacity examples have to state the per-slot cost.
- A host that hard-codes the stride or the old numbering is a real break. The
  version field, the `flags@12` handshake and a loud `ERR_UNSUPPORTED` are the only
  honest answer; silent reinterpretation is not.
- `SetRotation` (8) is a semantic change, not only a layout change; hosts get
  `ERR_INVALID_ARGUMENT` with a pointer to 13.
- Test count changes, so `dump-metrics` must run and be committed.
- No overlap with y103c (rapier submodule), so the two can land in either order.

# Plans

## Completed

- Completed the first two high-priority repair batches across Formula, Core FFI/arena, Cosmos, JNI, FFM, xtask, and Web: spherical monopole gravity, three-dimensional Barnes-Hut, rotating-frame inertial forces, shared-arena lifetime/event/handle safety, bridge alignment and overflow checks, articulation rollback, shell boundaries, Van der Waals/Maxwell/Kepler domain checks, radio ID contracts, JNI array lengths and empty slices, API documentation examples, and duplicate relativistic formulas.
- Added the JNI signature guard for 138 native declarations across six Java fixtures, the Web i18n guard, and P3-3/P3-4/P3-5 regression coverage. Test metrics now report 1928 tests.
- Cosmos now rejects `dt > 10s` consistently, uses the corrected attitude integrator, validates frame velocities, skips unavailable cross-root sources, preserves v4 archive compatibility, unloads only after a successful archive write, and explicitly restores missing cold-archive angular velocity as zero.
- The affected crates and `mps-test` compile successfully; targeted tests and `git diff --check` pass. Generated headers and repository-root `rapier/` vendor changes are excluded from source repairs.

## Audit 2026-12-03 (full-tree defect review)

Corrections proven by reading the sources; every item carries the file that proves it.

### P0 (crash or silent wrong result) — all fixed in wave 1

- [x] `WorldHandle` carries `magic` but no entry point reads it: 1023 exports only null-check, so a stale, forged, or wrong-typed pointer is dereferenced (`crates/mps-core/src/rapier/ffi/types.rs`). Fixed: one `world_ref`/`world_mut` helper doing null + alignment + magic + lock; 443 of 578 handle-taking exports hold the guard, the other 135 are forwarders into a guarded entry.
- [x] `world_destroy` frees without a magic check, so a double destroy is an immediate double free (`crates/mps-core/src/rapier/world.rs`). Fixed: pre-check, write lock, re-check under the lock, then free.
- [x] Only 46 of 1023 exports take `query_lock`, and the lock is acquired *after* a `&mut WorldHandle` already exists; the same omission was already observed once as `STATUS_HEAP_CORRUPTION` (`crates/mps-core/src/rapier/world.rs`). Fixed: the lock lives in the handle and every entry takes it through the helper.
- [x] `rigid_body.h` and `cosmos.h` define 15 macros with the same name; `ARENA_MAGIC`, `BODY_SLOT_STRIDE` (96 vs 256) and `CMD_SLOT_STRIDE` (32 vs 40) disagree. Fixed: `MPS_CORE_*` / `MPS_COSMOS_*`; the only shared names left are identical definitions.
- [x] The default Cosmos integrator (`Yoshida4`) never integrates rigid-body orientation: only `set_translation`/`set_linvel` are written back, so torque and `angular_damping` have no effect (`crates/mps-cosmos/src/world.rs`). Fixed: `integrate_body_attitude` on all five explicit paths plus the arena `AddTorque` command.
- [x] `keplerian_elements` feeds a dimensional angular-momentum component to `acos` and divides by its norm, so RAAN is `NaN` for every inclined orbit while the C entry returns `TRUE` with the slot cleared (`crates/mps-formula/src/integrators.rs`). Fixed: one implementation forwarding to `spaceflight::kepler::state_to_elements`, `clamp_unit` everywhere, `FALSE` + `ERR_INVALID_ARGUMENT` on a degenerate state.
- [x] `domain_catch_up` ignores `step()`'s return value, so a gap above ~11.4 h performs no step at all yet reports `caught_up = true` (`crates/mps-cosmos/src/world.rs`). Fixed.
- [x] 401 of 404 JNI `long world` arguments bypass the `wm`/`wcp` magic check; `is_valid` itself dereferences the caller's address, so a forged handle segfaults instead of erroring (`crates/mps-jni/src/lib.rs`). Fixed: all 401 go through `wm`/`wcp`.

### P1 (systematic)

- [x] `post_newtonian_full` computes a 1PN factor then discards it and rebuilds an `abs().clamp(1e-12, 1e-8)` term (`crates/mps-formula/src/integrators.rs`). Fixed: real test-particle 1PN; 2PN deliberately not folded in until it has a derivation.
- [x] `forest_ruth8_coefficients` states `a = 1/(2-2^(1/7)) ≈ 1.7089` while the value is `1.1162`; the documented 15 stages and the 9-stage implementation disagree. Fixed: Yoshida (1990) Table I, 15 stages, compile-time `Σλ = 1` + palindrome assertions, measured ratio ≈2⁸.
- [x] 62 of 74 `space_*` exports duplicate a same-named `mps-formula` implementation with ~46% identical lines. Fixed: 62 forward to the single formula implementation; the 12 that stay are `space_apply_*_to_body` wrappers that need `world_mut`/`add_force`, which a pure function layer cannot provide. No function had diverged, so there is no `// NOTE: diverged` in the tree.
- [x] `scientists/` holds 21 groups of byte-identical function bodies and a third copy of the same laws as the topical modules. Fixed for byte-identical bodies (33 functions → `pub use`); the 26 same-name/different-formula cases need a physics decision.
- [ ] `domain.rs` is adopted by 5 of 142 formula modules, so `ffi/convert.rs::formula_result` covers almost nothing. Partly fixed: `ffi_guard` now clears the slot on entry, so 41 entries that never cleared are correct, and 17 missing `set_error` sites were filled.
- [x] 435 `clear_error()` calls for 1023 exports: a successful call can leave a stale error, and a successful `world_step` can leave `ERR_CAPACITY` from a dropped arena event. Fixed: entry-clear in the helper; ring drops are counted in `world_get_shared_arena_dropped`.
- [x] `soft_body_step_mass_spring` / `soft_body_step_implicit` are documented integrators whose body is `let _ = (body, dt); clear_error(); ERR_OK`. Fixed: `ERR_UNSUPPORTED` + truthful docs.
- [x] `minecraft::set_global_tables` reads unbounded `i32` counts from a raw pointer: `i32::MAX` allocates ~48 GB and walks out of bounds. Fixed: `MPS_MAX_GLOBAL_MATERIALS` / `MPS_MAX_GLOBAL_PALETTE`.
- [ ] Two process-global mutable tables (`minecraft::GLOBAL_TABLES`, `cross_validate::LAST_DIVERGENCE_COUNT`) are shared by every world. `LAST_DIVERGENCE_COUNT` now lives on `PhysicsWorld`; `minecraft::GLOBAL_TABLES` is still a `static` (poison handling fixed, per-world move pending).
- [x] `collider.rs` passes the voxel source grid through a thread-local side channel, so a build and an insert on different threads silently lose it. Fixed: the grid rides in `ColliderMemHandle`.
- [ ] Body/collider/joint handles carry no world identity; two worlds that insert in the same order produce identical handles. Partly fixed: `live_bodies/live_colliders/live_joints` sets plus `live_body*`/`live_collider*` helpers, wired into `rigid_body.rs` (26 sites) and `collider.rs` (16); the remaining entry points still resolve a raw handle directly.
- [x] `rigid_body.h` declares ~31 symbols that the default feature set does not build, and `cbindgen.toml` keeps a hand-maintained 341-entry export list. Fixed: cbindgen `after_includes` block lists the gated exports per feature, and the `headers-cc` step fails when that block and `mps-test/build.rs`'s `FEATURE_GATED` table disagree.
- [x] `mps-core` is also a `cdylib`, so the same ~1000 symbols and independent thread-local error slots ship twice. Fixed: `rlib` only.
- [x] Domain archives drop angular velocity and report success; `world_store` encodes unrepresentable celestial sources in a way its decoder rejects. Fixed: optional `angvel` segment with a version window and an `angular_velocity_lost` flag; saving an unrepresentable source now fails instead of writing an unreadable file.
- [x] `gen-java` imports a `NativeMemory` class that does not exist and is never compiled; `mps-bindgen-macro`'s `#[jni]` family is unused and hardcodes the wrong export prefix. Fixed: helper generated, bool setter fixed, 43 classes compile in CI, `gen-java` now has a real two-pass layout solver that errors on unknown types and cycles; the dead `#[jni]` family deleted, and the surviving attribute macros validate their arguments.
- [x] Every long-horizon numerical regression test is `#[ignore]`, so CI never runs an energy or orbit drift check. Fixed: nightly `long-run` job.
- [x] No `--all-features` job, no `cargo audit`. Fixed: `features` job + `verify` step, `audit` job.
- [x] No Miri/ASAN. Fixed as non-blocking nightly lanes (documented as such: Miri cannot run the vendored rapier SIMD paths yet). Benchmarks are still the `#[ignore]`d evidence tests, which the nightly `long-run` job now actually executes.
- [x] **Done**: no comment under `crates/` carries CJK any more - the guard holds every path at **0** and counts only text outside string literals. What survives is *data*, and it is bounded in its own column: `mps-formula`'s 11 `name_zh` display names, `mps-cosmos`'s 6 default body/domain names, `mps-test`'s 9 assertions and the Chinese "tests" label its docs guard matches, `mps-web`'s 2 switcher labels. The scan itself used to be fooled by *encoding damage*: `mps-gpu-abi` and `mps-wgpu` held 1054 characters that were a `U+2500`/`U+00D7`/em-dash destroyed by an ANSI round trip (`鈹€`, `脳`, `鈥?`), not Chinese prose; those are repaired and the tree is clean. History: 12,344 lines of CJK comments against the English-only rule. A per-crate ratchet now fails on any increase. Done: `mps-jni`, `mps-ffm`, `xtask`, `mps-bindgen-macro`, `mps-core` (source **and** `rigid_body.h`) are at **0**; `mps-formula` is at **11** and `mps-test` at **8**, both being `name_zh`/frame-name data that must stay Chinese; `mps-web` is at **3** (the language switcher's own labels). `mps-cosmos` source is the last crate still being translated.

## Open Issues

### High priority

- [x] Resolve the vendored Rapier/Parry formatter and compiler baseline so the full `cargo fmt --check` and workspace acceptance gate can run cleanly. **Done**: parry's `chain_method!` required a trailing comma per argument, so the line shape rustfmt produces stopped matching and the crate failed to compile whenever the file was formatted; the arm now takes an optional trailing comma (parry 30df500) and the file is stable under fmt, so `cargo fmt --all --check` is green instead of having to skip it.
- [ ] Design archive v5 to persist angular velocity while retaining v4 reading and migration support.
- [ ] Complete a capacity-safe design for the legacy bridge slot ABI; its current ABI has no capacity parameter, so native code cannot prove the caller allocation size.
- [ ] Decide and implement Cosmos body removal, body angular velocity/torque, and flight C ABI; keep collision in design review.

- [x] ASAN reported a heap-use-after-free when a destroyed `WorldHandle` was passed back in: the stale-handle check read `magic` (offset 22408 of the 22416-byte allocation) after `Box::from_raw` freed it. Fixed: liveness now comes from the `LIVE_WORLDS` registry, the world lock lives there behind an `Arc`, and waiters re-check registration after acquiring it. `world_destroy` frees the world in place and keeps the 16-byte handle shell, so a destroyed address is never reused and a stale pointer can never name a newer world.

### Numerical and physics

- [ ] Re-derive and benchmark J3/J4, 1PN/2PN, and full Lambert convergence including retrograde transfers; current code has domain and finite-result guards only.
- [ ] Unify and verify Cosmos and Formula perturbation, orbital diagnostics, frame reparenting, cross-root, and archive boundary behavior.
- [ ] Define the concrete equation-of-state contract for the Maxwell relation; it currently returns `None` when no EOS is supplied.

### JNI, tooling, and Web

- [ ] Extend JNI signature checks to dynamic-library symbols and feature-specific exports; the current guard checks source DSL against seven Java fixtures.
- [x] Validate every Web API example against generated headers, rendered anchors, duplicate IDs, and derived metrics. `xtask web-audit` now runs seven checks: i18n parity, anchor integrity, sidebar `NAV` reachability, duplicate ids, metric-card literals, ABI symbols across every page, and unused Fluent keys. The symbol check reads the two generated headers plus the `mps-ffm` probe cdylib, which publishes no header. The pages documented `rigid_body_create_dynamic` (never existed) and the private `PhysicsWorld::batch_add_colliders` instead of `world_batch_add_colliders`; both are corrected. `crates/mps-test/src/web/web_audit_guards.rs` pins the same invariants from outside the binary crate.
- [ ] Make `gen-java` fail on unknown types, enum parsing, nested layouts, and unsupported arrays, or generate those types correctly; compile generated Java in CI.
- [x] Finish remaining Web content checks, language-cookie validation, and sidebar reachability checks. The sidebar check parses `const NAV` in `layouts/mod.rs`, whose entries never appear as a `t!("…")` or `href: "#…"` literal, and requires every `sec-*` section to be reachable and every label key to exist in both locales.

### Engineering quality

- [ ] Port the `wip/soft-data-move` sleep guard onto the current implementation; do not merge the stale branch.
- [ ] Delete or archive stale branches: `pr-2`, `pr-3`, `pr-4`, and `merge/space-motor-extensions`.
- [ ] Create the numeric-domain migration inventory and ABI compatibility plan.
- [x] Add Miri, ASAN/nightly, and `cargo audit` CI checks. Now in `sanitizers.yml` and `nightly.yml`, run nightly and on demand.
- [ ] Complete function-level audits for the remaining core files that only received static scanning, prioritizing `from_raw_parts`, `Box::from_raw`, capacity multiplication, handle lookup, and feature gates.

## Web redesign — deep-space dark (mps-web)

- [x] Implement the deep-space theme, responsive shell, mobile drawer and on-this-page rail.
- [x] Connect the top bar, document search, scroll spy, code controls and footer.
- [x] Match the section order to the sidebar, with Moons following the Cosmos chapters. The browser found 30 sections including Home.
- [x] Use shared chapter styles for Force Queue, Moons and Soft Body. Allow long identifiers to wrap in narrow prose columns.
- [x] Refresh the page metadata and favicon.
- [x] Localize the new UI, hero, navigation and footer. Replace the obsolete 107 / 557 / 720 figures with generated metrics. The home page's hand-written "300+" is now `FORMULA_FN_COUNT`, generated by `dump-metrics` from the `pub fn` / `pub unsafe fn` declarations in `mps-formula`.
- [x] Complete the chapter-by-chapter editorial pass in both Fluent catalogs. Editing `.ftl` requires an exception to the repository's file-format rule. The exception was granted for this pass: 46 keys that no page could request were removed from both catalogs (1023 → 977 per locale), three comment headers left empty by the removals were dropped, and a stray `valsharkin` token that corrupted a `zh-CN` sentence was corrected against the English side.
- [x] Run package formatting, Clippy, web-audit and the mirror locale guard. Capture in-memory headless screenshots at 1440, 1024 and 390 px and exercise search, language deep links and the mobile drawer. The final SSR build rendered both languages at all three widths with document width equal to viewport width in all six cases.

## Segmented arenas (landed 2026-12-06)

The 256 MiB arena cap was never a layout requirement: it existed to stay far
away from `java.nio.ByteBuffer`'s `int` index, which caps one host mapping at
2 GiB. Both arenas now span several mappings of at most 1 GiB each.

- [x] One logical layout, N physical segments; a cut never splits an access unit
      (cuts land on a region boundary, or on a stride multiple inside a region).
- [x] Eight additive accessors per crate (C ABI + JNI) describing each segment
      and its body / handle range; `address` + `size` keep meaning segment 0.
- [x] Header `flags` bit 0 marks a multi-mapping arena, so a pre-segmentation
      host stays correct for every arena it could have created.
- [x] Capacity caps 1e6 -> 1e8, total cap 256 MiB -> 1 TiB, `ABI_VERSION` 4 -> 5.
      `ARENA_VERSION` stays 3: the logical layout did not move.
- [x] The plan is a pure function of the capacities, so `world_store` rebuilds
      the same segment shape on restore without an archive change.
- [ ] mps-web: document segmentation once the `.ftl` write exception is granted
      again; the two READMEs carry the "2b" section for now.
- [ ] Optional follow-ups: one host helper that resolves a logical offset to
      `(segment, local offset)`, and huge-page-backed segments.

## GPU extraction into loadable libraries (2026-12-07)

Decision: every GPU path leaves the host build. The three device implementations
- the fluid SPH pair stage (`particle_pipeline/gpu`, 1 446 lines), the soft-body
strain limiter (`soft_pipeline/gpu.rs`, 572) and the rigid contact relaxation
(`rigid_gpu/gpu.rs` + `gpu_kernel.rs`, 617) - move out of the vendored
`rapier/` submodule into cdylibs that the host only opens at run time. A build
with no GPU library is a pure-CPU engine that still reports truthfully why a
step stayed on the CPU.

Why: `wgpu` + `pollster` + `bytemuck` are linked into `mps.dll` today through
`mps-core/gpu -> <fork>/gpu`, so the JVM library carries a graphics stack it
usually never uses, and the decision is frozen at build time. A loadable
library makes the choice a deployment decision, keeps one host binary for every
machine, and lets a second vendor (CUDA) exist without touching the host.

### Crate graph

```text
mps-core (rlib, host)
  |  dlopen("mps-gpu")  <- MPS_GPU_LIB, else next to the host library
  v
mps-gpu.dll   dispatcher: backend order, policy translation, GpuInfo
  |            aggregation, process-wide report
  |-- dlopen("mps-wgpu") --> mps-wgpu.dll   wgpu 29 compute backend
  `-- dlopen("mps-cuda") --> mps-cuda.dll   CUDA backend
```

- `crates/mps-gpu-abi` (rlib, no dependencies): the contract only -
  `#[repr(C)]` structs, the symbol table, `MPS_GPU_ABI_VERSION`, the error
  codes, one panic barrier. Statically linked into the host and every backend.
- `crates/mps-gpu` (cdylib): the dispatcher. Owns backend order
  (`MPS_GPU_BACKEND`, default `cuda` then `wgpu`), policy translation, and the
  aggregate report. Opens backends lazily from its own directory.
- `crates/mps-wgpu` (cdylib): the three device objects ported from the fork;
  the WGSL kernels are unchanged.
- `crates/mps-cuda` (cdylib): the same operations in CUDA. Kernels are embedded
  CUDA C compiled by NVRTC at run time through `cudarc`'s dynamic loading, so
  the crate builds without a CUDA toolkit and answers `BackendUnavailable` when
  `libcuda`/`libnvrtc` are missing.
- `crates/mps-core` (rlib): the dlopen + per-symbol `dlsym` loader, the `dyn`
  device implementation the fork's pipelines call into, reason code 10, and the
  C ABI / JNI registration entries.

Boundary rule: a backend may not name a rapier or mps-core type. It sees only
`mps-gpu-abi` structs plus raw pointers to the caller's `f32`/`u32`/`f64`
arrays, so every precision conversion, every determinism-relevant ordering
decision and all statistics bookkeeping stay host-side, where they are today.

### Contract (`mps-gpu-abi`)

One exported symbol per operation, resolved by name (no vtable):

- `mps_gpu_abi_version_v1() -> u32` - mandatory first lookup; the loader
  refuses a library that does not match, before any other symbol is used.
- `mps_gpu_probe_v1(&config, &mut info, &mut handle) -> i32` - adapter
  discovery, device creation, pipeline construction (was `Runtime::probe` plus
  `Pipelines::new` and `create`).
- `mps_gpu_retain_v1(handle) -> handle` / `mps_gpu_release_v1(handle)` -
  refcount, so a cloned pipeline keeps sharing one device as it does today.
- `mps_gpu_info_v1(handle, &mut info) -> i32`.
- `mps_gpu_fluid_step_v1(handle, &input, &output) -> i32` - the whole
  `run_step`: bucket-budget check, uploads, the three dispatches in order
  (`gather -> density -> force`), read-back, unpack into caller buffers.
- `mps_gpu_soft_project_v1(handle, &input, &output) -> i32` - the strain
  limiter's two dispatches.
- `mps_gpu_rigid_relax_v1(handle, &input, &output) -> i32` - the contact
  relaxation's iterations.
- `mps_gpu_healthy_v1(handle) -> i32` and
  `mps_gpu_last_error_v1(handle, &mut error) -> i32` (kind + copied message,
  two-call length protocol), so the host owns the latch and the report.
- Layout queries (`mps_gpu_cells_stride_v1`, `mps_gpu_out_stride_v1`,
  `mps_gpu_workgroup_size_v1`, `mps_gpu_neighbor_cells_v1`,
  `mps_gpu_kernel_params_size_v1`), so no stride is ever hard-coded twice.

Inputs are flattened views of data the host already owns: for the fluid step
`pos_mass` (`n * 4 f32`, x/y/z/mass), `vel` (`n * 4 f32`), `cells` (`n * 28
u32`, 27 neighbour slots with `u32::MAX` for an empty cell), `offsets` (`n + 1
u32` bucket prefix sum), `cell_starts` (`table_size + 1 u32`) and one
`KernelParams` uniform (48 B, byte-identical to today's `#[repr(C)]` struct).
Outputs are caller-allocated `f32` buffers for density, pressure, the three
force vectors and the neighbour counts. `plan_buckets` stays in the fork: it is
pure CPU work over `Grid` + `SoaParticles`, and keeping it there leaves the
library a kernel runner with no access to rapier's layout rules.

The determinism contract of the current implementation must be restated in the
ABI documentation, because the library can no longer enforce it: the cloud
arrives in cell-slot order, `offsets` is an exact per-particle reservation (no
atomics in the gather), buckets are insertion-sorted by neighbour slot so the
accumulation order matches the CPU, one particle per invocation, and
`bucket_len` is re-zeroed every step. Bit-exactness with the CPU is still not
claimed (FMA contraction); the tolerance stays `1e-4` relative over
`max(1.0)`.

Error kinds mirror `GpuUnavailable`: `Disabled`, `NoAdapter`,
`PrecisionMismatch`, `InitFailed`, `DeviceLost`, `TooFewParticles`,
`BudgetExceeded`, plus `LibraryMissing` and `BackendUnavailable`. The two new
kinds exist because "the feature was not compiled in" no longer describes the
failure mode.

### Host side (`mps-core`)

- `rapier/gpu/loader.rs`: one `OnceLock`-cached handle. Search order is
  `MPS_GPU_LIB`, then the directory of the host library (`mps.dll` /
  `libmps.so`), then nothing. Every required symbol is resolved up front; a
  single missing name rejects the whole library, so a partially upgraded
  backend cannot be used by accident. Loaded handles are never unloaded: the
  backend hands out `&'static` rodata (vendor names) that outlives the call.
- `rapier/gpu/device.rs`: the `dyn` device implementation that the fork calls.
  It marshals `SoaParticles`/`Grid`/`SoftSoa`/`EdgePack`/`BodyPack`/
  `ContactPack` into the flat ABI views, widens `f32 -> Real`, and maps error
  kinds back onto `GpuUnavailable`.
- Registration, so a JVM can point at a library the engine would not find:
  `gpu_register_library(path)` and `gpu_register_library_bytes(bytes, len,
  name)` (the byte form writes a temp file first, because no supported platform
  loads a library from memory). Both are process-wide, both are refused once a
  GPU latch has closed, and both keep the previous library if the new one fails
  to load.

### Fork changes (`rapier/` submodule)

- Delete `gpu = ["dep:wgpu", "dep:pollster", "dep:bytemuck", "std"]` and the
  three dependency lines. The fork keeps no graphics stack at all.
- `particle_pipeline/gpu/`, `soft_pipeline/gpu.rs` and `rigid_gpu/gpu.rs` are
  replaced by device proxies that keep everything the host owns today: the
  policy checks (`gpu_allowed`, `adapter_allowed`, thresholds), the two
  latches (`gpu_failed`, `GPU_FORCED_OFF`), the "why not GPU" report, the CPU
  planner (`plan_buckets`) and the epilogue. Only the device work crosses.
- New injection point (`rapier/src/dynamics/gpu_host.rs`): `trait
  GpuParticleDevice`, `GpuSoftDevice`, `GpuRigidDevice`, a `GpuHost` struct of
  three factories, and `install_gpu_host(...)`. With no host installed the
  proxies answer `GpuUnavailable::LibraryMissing`, which is exactly today's
  `FeatureNotEnabled` branch with a truer name.
- `GpuUnavailable` gains `LibraryMissing`; `UnsupportedPlatform`,
  `GpuConfig::max_particles`, `PairAccumulation` and `SoaParticles::pack_gpu`
  are dead today (no consumer anywhere) - they are dropped in the same pass
  rather than frozen into the new ABI. This is a deliberate public-API cleanup
  of the vendored fork, recorded here because it is a break.

### Published ABI additions

Additive only; nothing existing is renamed or repurposed.

- `MPS_FLUID_GPU_UNAVAILABLE_LIBRARY_MISSING = 10` and
  `MPS_SOFT_PIPELINE_GPU_UNAVAILABLE_LIBRARY_MISSING = 10`. Code 2 stays
  defined with its old meaning and is simply never produced again.
- C ABI: `gpu_register_library`, `gpu_register_library_bytes`, `gpu_available`,
  `gpu_copy_backend_name` (+ the `world`-level report entries that already
  exist keep their numbers).
- JNI mirror of the same four entries under the existing
  `org.polaris2023.mps.MPSNative` prefix, declared in the Java fixture.
- No new generated header: the `mps-gpu-abi` contract is a private library
  ABI, not part of `rigid_body.h` / `cosmos.h`, so the `headers` and
  `headers-cc` steps must stay byte-identical.

### Tests

- New `crates/mps-test/src/gpu/` folder behind a new `gpu` feature of
  `mps-test` (no `#[cfg(test)]` in any source crate, including the three new
  ones):
  - loader contract: absent library -> reason 10 and a text report; wrong ABI
    version -> rejected, previous library kept; missing symbol -> whole
    library rejected; registration by path and by bytes; register-after-latch
    refused.
  - a fake backend cdylib built from a fixture crate, so the loader is tested
    against a real `dlopen` instead of a mock.
  - parity tests that run only when a real backend is present (environment
    gated, like the current `RAPIER_GPU` guards): a GPU step must reproduce the
    CPU step, then reproduce it again on the second step.
  - the fork's own GPU tests (`rapier/crates/*/tests/rigid_gpu*.rs`, the
    in-source `#[cfg(test)]` modules of the three device files) move here,
    because their subject moved.
- `verify_ffi_guard` is extended to the new crates: every `extern "C"` in them
  goes through the panic barrier, exactly like the host entries.
- `dump-metrics` after the test-count change; both READMEs get the new
  "loadable GPU" section.

### Phases

- [x] g301 contract crate + host loader + reason 10 + registration entries +
      mirror tests; the host stays pure CPU, `xtask verify` green. `crates/mps-gpu-abi`
      holds the structs, the status codes and the symbol table; `mps-core::rapier::gpu`
      holds the loader (`MPS_GPU_LIB` -> executable directory -> working directory,
      version check, all-or-nothing symbol resolution, never unloaded), the
      `dyn GpuDevice` adapter, the four new C entries and `ensure_installed()`
      wired into `world_create`.
- [x] g302 `mps-gpu` dispatcher + `mps-wgpu` fluid backend; port
      `particle_pipeline/gpu` and delete it from the fork; `ParticlePipeline`
      goes through the injection point. The dispatcher tries CUDA then wgpu
      (`MPS_GPU_BACKEND` reorders, an explicit selection never falls back) and
      forwards the same `mps_gpu_*_v1` names. The fluid half keeps `plan_buckets`,
      the packing into flat arrays and the unpacking host-side, so the device
      runs the three passes over caller-provided buffers.
- [x] g303 `mps-wgpu` soft + rigid backends; port and delete the other two
      modules. Both keep their dispatch loops device-side and their packing
      host-side; `BodyPack::set`, the soft projector and the relaxer now go
      through the seam, and the three copies of `Buffer`/`WORKGROUP_SIZE` collapsed
      into one `device` module.
- [x] g304 `mps-cuda` with all three operations (NVRTC at run time, stub
      answers when the driver stack is absent). Verified live on this machine:
      `nvcuda.dll` loads, `cuInit` succeeds, one device, primary context current,
      and the probe answers `11` naming the missing NVRTC library.
- [x] g305 delete the host `gpu` features, update both READMEs and the POA,
      write the devlog entry, run `xtask verify`.

### What the extraction actually removed

- `wgpu`, `pollster` and `bytemuck` leave the fork entirely: the `gpu` cargo
  feature, the three device modules and their dependencies are gone, so `mps`
  links no graphics stack and no driver is even searched for unless the host
  opens a GPU library.
- Dead policy surface went with it: `GpuUnavailable::UnsupportedPlatform`,
  `GpuConfig::max_particles`, `PairAccumulation` and `SoaParticles::pack_gpu`
  had no consumer anywhere, so they were dropped instead of being frozen into
  the new ABI. `GpuUnavailable` gained `LibraryMissing` and
  `BackendUnavailable`, and `GpuBackend` gained `Cuda`.

## Ascend NPU and Kirin GPU backends (2026-12-07)

The loadable-library design was built so a new vendor costs one crate and one name
in the candidate list, not a rebuild of the engine. This round spends that: Huawei
hardware gets two backends, because "Huawei GPU" and "Huawei NPU" are two
completely different stacks.

- [x] h401 `crates/mps-cann`: Ascend NPU through CANN / AscendCL. `libruntime.so`
      / `libascendcl.so` are opened at run time and the driver is bound by name
      (`aclInit`, `aclrtGetDeviceCount`, `aclrtCreateContext`, `aclrtMalloc`,
      `aclrtMemcpy`, `aclrtCreateStream`, `aclrtBinaryLoadFromData`,
      `aclrtBinaryGetFunction`, `aclrtLaunchKernel`), so a CANN version that lacks
      a symbol answers "this backend cannot run here" instead of crashing.
- [x] h402 `crates/mps-cann` kernel delivery, because Ascend has no runtime
      compiler: prefer a precompiled binary directory named by `MPS_CANN_KERNEL`,
      else compile `kernels/*.c` with `ccec`/`bisheng` in `build.rs` when the
      toolkit is present, else answer `STATUS_BACKEND_UNAVAILABLE` with the text
      that says which of the two is missing. The crate must build and load on a
      machine with no CANN at all, which is the only state testable here.
- [x] h403 `crates/mps-opencl`: Kirin / Maleoon GPUs through OpenCL 1.2+. The
      loader (`OpenCL.dll`, `libOpenCL.so.1`,
      `/System/Library/Frameworks/OpenCL.framework/OpenCL`) is opened at run time
      and the kernels are OpenCL C compiled with `clBuildProgram`, so this backend
      needs no SDK at build time. Device selection prefers a GPU over a CPU over
      an accelerator, and refuses a device whose workgroup limit is below ours.
- [x] h404 both crates implement the same twelve exports and the same three
      stages as `mps-wgpu` and `mps-cuda`, in `f32` only, with the precision gate
      (`allow_f32_on_f64`) and the grow-only buffer policy. Ascend has no `f64`
      at all, so the gate is not optional there.
- [x] h405 dispatcher: the candidate order gains both names -
      `cann` -> `cuda` -> `wgpu` -> `opencl` - so a dedicated accelerator wins over
      the portability layer, and OpenCL stays the last resort because its
      determinism story is the weakest of the four.
- [x] h406 published ABI: `MPS_FLUID_GPU_API_CANN = 5` and
      `MPS_FLUID_GPU_API_OPENCL = 6`, plus `GpuBackend::{Cann, OpenCl}` in the
      fork. Additive; no existing code changes meaning.
- [x] h407 mirror tests: the ABI contract pins the API codes against the
      published constants and the five library name stems, so a rename cannot
      silently break the dispatcher's file-name derivation.

### Follow-ups the GPU rounds could not finish

- [ ] A fixture backend `cdylib` built from `mps-gpu-abi` alone, so the mirror
      can drive a real `dlopen` success, a version-mismatch refusal and a
      missing-symbol refusal end to end instead of only the failure paths.
- [ ] Backend/CPU parity tests for the three stages (fluid within `1e-4`, rigid
      within `2e-3`, soft bit-identical when no device ran) need a machine with
      a driver; they run on the `mps-wgpu` side of this workstation but not in CI.
- [ ] The CUDA kernels have never been compiled: no `nvcc`, no NVRTC and no C
      compiler for CUDA C exist here, so `sqrtf` availability, the prelude's
      self-declared vector types and `cuModuleLoadDataEx` accepting the PTX are
      unverified until a CUDA machine runs them.
- [ ] A JNI-side fixture that loads a real backend in a JVM (`System.load` plus
      `gpuRegisterLibrary`) and asserts the report switches from `10` to a
      device reason.

### Risks

- CUDA cannot be built or verified on this machine (no `nvcc`, no CUDA
  toolkit); the NVRTC-at-run-time design is what keeps it honest here, and the
  first real verification has to happen on a machine with the toolkit.
- The parity tests need a device. An NVIDIA GTX 1060 (and an Intel UHD 630) is
  present here, so the wgpu backend can be exercised for real; CI runners
  without a GPU only cover the "no adapter" branch.
- One extra `dlsym` indirection costs nothing per step: the call count stays
  one call per stage with bulk pointers, never per particle.
- ABI drift is the real hazard of a per-symbol contract. The version symbol
  plus the up-front resolution of every name is the mitigation; a silently
  stale backend is not loadable.

## Next steps

1. Resolve the vendor baseline and restore the full acceptance gate.
2. Finalize archive v5 and compatibility tests.
3. Harden the generator, dynamic ABI/JNI export checks, and Web example validation.
4. Complete J3/PN/Lambert numerical work using reference data.
5. Finish stale-branch cleanup, numeric-domain migration, CI safety checks, and the legacy comment policy.

## Open items after the 2026-12-07 correctness round

The three-way audit behind the 2026-12-07 fix round left these undecided. Each is a
design question rather than a defect to patch quietly, which is why it was not touched
while the silent-loss and wrong-number items were.

- [ ] `tire_model_update` computes the tyre forces and documents that the host reads them
      back with `tire_model_get_forces`, but nothing in the engine applies them: the
      vehicle loop has no last leg.
- [ ] `soft_upstream`: `set_cohesion_glue` is handed `None` every step, so
      `soft_body_set_cohesion` has no effect on the solve; and the fragments a tear
      produces are reclaimed as orphans each step, so `soft_body_set_tear` breaks edges
      without leaving pieces to read.
- [ ] The world archive does not persist perturbation settings: a saved world comes back
      with drag / radiation pressure / solar wind / dynamic friction off.
- [x] `ingress` published `capacity`, `slots` and `enabled` as three independent atomics
      while `push` read them independently, so a reader could pair a pointer from one side
      of a resize with the count of the other and index past the smaller buffer. Done: the
      three fields are one published word (`ptr | log2(capacity) | enabled`, the low bits
      taken from an alignment the allocation guarantees), read once by `push` and once by
      `drain`; the enable bit folded in because `push` needed it in the same load, and a
      disabled ring keeps its buffer so pending commands still drain. Chosen over the
      epoch/CAS-retry because the retry cannot rewind a reservation a reset has already
      discounted, so it needs a ticket floor in the same word - while the packed word alone
      removes the fault. What survives: a producer overlapping an `enable` keeps its word
      and writes into the retired buffer (memory safe, command not drained), so
      `world_ingress_enable` stays a quiesced-producer call. No C ABI change, header
      untouched. Proof: `rapier::ingress::a_publication_keeps_the_slot_count_of_its_own_buffer`
      drives the read/publish order by hand (retired word across a shrink, ticket 1 landing
      on word 9 of a 9-word buffer); `resizing_while_writers_run_keeps_the_ring_consistent`
      is the statistical twin.
- [ ] GPU report surface: `MpsGpuInfoV1` (vendor, driver, device class, precision) is
      filled by every backend and never read, and `retain` / `backend_count` / `info` /
      `healthy` have no consumer. Decide whether the host report grows a device identity
      and a health latch, or whether those symbols leave the contract.
- [ ] Declared capability with no exit: `flight/**` (~44 kB), `orbit_diagnostics`, the
      `orbit.rs` diagnostic helpers, nested rotating frames, the tidal/eclipse switches
      that no host can turn on, the `frame_scope` cross-frame collision hook, and
      `mps-gpu`'s unused backend-selection symbols.
- [ ] ABI fields declared but never modelled: `NBodySolverParams.multipole_order` and
      `Sgp4SecularRates.mean_motion_dot`. Their docs now say so; implement them or retire
      them with the next breaking version.
- [x] `gpu_register_library_bytes` wrote one uniquely named temporary file per call and
      never removed it, because the image stays mapped. Done: content-addressed instead of
      per-call - `<temp>/mps-gpu-<label>-<fnv1a64>` - so a repeat registration reuses the
      file (and does not rewrite it, which Windows refuses for a mapped image), while two
      images get two names. The file still lives until process exit: `dlopen` /
      `LoadLibrary` keep their own reference and a removed path unmaps nothing, so the
      leak is documented rather than torn down. The write and the open now share the
      loader lock, so two threads cannot truncate a file the other is mapping, and a file
      that cannot be overwritten (hash collision) falls back to a per-call name. The used
      path is discoverable: `rapier::gpu::library_path` reports it and `image_path`
      computes it in advance. Rust surface only - the C entries' doc comments were left
      byte-identical, so `rigid_body.h` did not move. Tests:
      `gpu::loader_contract::identical_images_share_one_temporary_file` (one file for one
      image, two for two, reuse leaves a same-length sentinel alone) and
      `the_loaded_path_is_reported_with_the_library`.
- [ ] The `mps-test` finiteness sweep covers 86 of the 143 entries that have neither a JNI
      binding nor a test reference. The `thermodynamics_*` / `matmech_*` scalar wrappers
      are still outside it - one of them returned `TRUE` plus `inf` until this round, so
      they belong in the table.
- [ ] `mps-core`: the enum-decoder hardening and the `ERR_CAPACITY` paths were added
      without a negative test each (the reachable ones are covered by the existing
      suites); a table-driven "unknown tag is rejected" sweep would pin them.
- [x] The atmosphere was a single exponential with `H = 8.5 km` (`EARTH_SCALE_HEIGHT`);
      the 2026-12-07 launch test measured it at ~3x too thick at 50 km and ~17x too thick at
      100 km while collapsing to nine orders of magnitude too thin at 400 km. Done: the
      terrestrial model is now the US Standard Atmosphere 1976 (`standard_atmosphere_density`,
      seven analytic layers to 84 852 m geopotential, the standard's tabulated densities
      log-interpolated to 1000 km, a documented extrapolation above that), reachable from the
      C ABI as `space_standard_atmosphere_density`. Both perturbation paths call the one
      model-selecting entry (`atmosphere_density_at_model`) and a guard test fails if they
      diverge. Remaining: every non-terrestrial body still uses the exponential, and there is
      no table for the gas giants or Titan yet; above 1000 km is an extrapolation.
- [x] Time-varying atmosphere: done 2026-12-07. `cosmos_world_set_space_weather` feeds the
      F10.7 proxy into the drag path (off by default, bit-identical when unset, 10.38x density
      for a 70 -> 200 sfu swing), it survives neither the archive nor a world restore by design,
      and both perturbation paths take it from one `AccelContext` field.
- [ ] Per-height solar-activity response: one `alpha` is height-independent, so the real
      thermospheric behaviour (a far stronger response at 400 km than at 120 km) is left to the
      caller as `alpha * h / 400 km` instead of being in the model. A per-height alpha table, or
      a Jacchia-style fit, is the next step.
- [ ] `orbit_integration` / `max_sh_degree` semantics: at LEO radii the engine selects
      the closed-form ellipsoid model and `max_sh_degree` only takes effect above `2 Re`,
      so a host asking for degree 2 at 200 km silently gets J2-from-flattening only.
      Worth saying so in the header rather than only in a test comment.

## `origin/fast-interaction` merge decisions (2026-12-07, human)

The branch forked 165 commits ago with seven commits. A real merge is not an option: a
`merge-tree` trial reports 244 conflict hunks across 40 files, `AGENTS.md` among them
(human-only), and the two lines disagree about the core data path.

- [x] Taken (2026-12-07, `b-1` round): `world_batch_add_forces_at_points` +
      `ForceAtPointRequest`, the four `clear_user_{force,torque}_after_step` switches,
      `rigid_body_set_next_kinematic_rotation`, `world_collision_event_capacity`, plus six
      mirror tests. Ported onto our own handle guards, not their raw pointer casts.
- [x] Already ours by another route, nothing to merge: `query_lock` removal (we replaced it
      with the world gate plus the live-body registry), and their radio / bodies / voxel /
      minecraft / JNI work (strict subsets of ours: identical function sets, identical test
      names, plus one extra `take_results_limited` we have and they do not).
- [x] Not merged by instruction: `AGENTS.md`; the `rapier` submodule pointer (both lines
      moved it).

# Shared-arena extraction into `mps-arena` (2026-12-08)

The workspace ships two shared-memory arenas that speak one protocol over two
payloads: `mps-core`'s (bodies, colliders, commands, events, force report) and
`mps-cosmos`'s (body slots carrying a coordinate index, commands). Each carried
its own copy of the header wire format, the SPSC ring, the command table and the
segment plan — which is how the command ring silently diverged once already: the
same host write meant `SetPose` in one arena and `SetVelocity` in the other. A
third copy was about to be written for a `sun.misc.Unsafe` accessor.

- [x] a601 new crate `crates/mps-arena`: `std` plus atomics and no workspace
      dependency (the `mps-gpu-abi` rule), so an accessor can describe or drive an
      arena without linking a physics engine. Modules `layout`, `header`,
      `segments`, `ring`, `holes` — the names and the split `mps-core` already
      used, so the move is reviewable file by file.
- [x] a602 the per-crate numbers left the machinery for `layout::ArenaSpec`
      (magic, layout version, header size, the four strides, the four capacity
      caps, segment size / count / total and the segmented flag). `mps-core`
      supplies its own; `mps-cosmos` supplies its 256-byte body stride and
      version 4 in the next round.
- [x] a603 `rapier::shared_arena` became the adapter: a `SharedPhysicsArena`
      newtype over `mps_arena::Arena` with `Deref` for the protocol methods, plus
      the rapier-typed payload (`apply_pending_commands`, the flush loops, the
      force report, the event-handler bridge). Every path the module exported
      before still resolves, so no other file in `mps-core` changed.
- [x] a604 the published `rigid_body.h` is byte-identical. cbindgen does not
      follow a re-export out of another crate, so `shared_arena/c_abi.rs`
      restates the three C-visible wire declarations (`CommandType`,
      `CMD_ARG_COUNT`, `QUAT_NORM_TOLERANCE`) and pins each to the canonical
      `mps-arena` value in a compile-time assertion: a renumbering there fails the
      build instead of shipping a header that disagrees with the machinery.
- [x] a605 mirror `crates/mps-test/src/arena/` (one file per protocol module)
      behind a new `arena` feature, plus the `arena` rule in
      `guards/verify_module_mirror`. The tests pin the command table
      (encode/decode per variant), the SPSC ring (write/drain/reset, overflow
      clamp, rejection counter), the segment arithmetic across boundaries, the
      hole / tail-reclaim rule and a header round trip.
- [x] a606 CI: `-p mps-arena` joins the `core` job's package list, so fmt,
      clippy and doc tests cover it without a new workflow.
- [x] a607 `mps-cosmos`'s arena is an adapter too: `cosmos::arena::SharedArena`
      is now a newtype over `mps_arena::Arena` with `Deref`, so the header, the
      SPSC command ring, the command table, the rejection counters and the whole
      segmented plan (region list, cut rule, descriptor table, allocation,
      `segment_*` accessors) are the shared crate's. **Shared now:** those five
      pieces plus the "push, drain a batch, reset the index" ring contract and
      the tail-reclaim rule (`finish_body_flush`). **Still cosmos-owned:** the
      `ArenaSpec` numbers ("COSMAREN" magic, layout version 4, 128-byte header,
      256-byte body slot, 1 GiB x 1024 segments, the capacity caps,
      `flag_segmented`); the body-slot payload that names a place - the
      big-endian two's-complement sector and universe-domain index blocks, their
      `edge_exp` sentinels, and the seqlock writer that has to cover the whole
      256-byte record in one window; and the two flush loops that read
      `RigidBodySet` and the frame graph (`ChunkRef`). The command table and the
      quaternion tolerance stay *declared* in a private `c_abi` module - cbindgen
      does not follow a re-export out of another crate - with every published
      number pinned to `mps-arena`'s canonical value by a compile-time
      assertion, the shape `mps-core`'s adapter already uses. `include/cosmos.h`
      is byte-identical and no `cosmos_*arena*` entry changed; `world.rs` and
      `ffi.rs` needed no call-site edit (`Deref` covers them, and only
      `drain_commands` keeps an inherent wrapper so a ring overrun still lands in
      the rejected-command counter). `mps-test`'s cross-crate parity guard passes
      unchanged. Two layout facts a reader should know: the logical layout now
      also reserves the protocol's three fixed regions (force report 1 024 B,
      integration params 40 B, force summary 64 B) between the handle map and the
      command ring, so the command-ring offset moves and `size()` grows by
      1 128 B - hosts read both from the header and from the arena-size entry,
      the header now also carries the offsets of the two regions this arena
      leaves empty (collider slots, event ring), and the published layout
      version stays 4 because `cosmos.h` may not change; and the two slot
      regions cosmos does not have (colliders, events) still need a positive
      stride, because `mps-arena`'s segment planner divides by it, so they
      publish the command-slot stride at capacity 0. Two mirror tests
      in `cosmos/arena.rs` were rewritten to state those invariants
      layout-agnostically (the ring is the last region; the segment plan tiles
      the size the creator allocates) instead of hard-coding the old offsets.


- [x] a608 optional regions are genuinely optional (supersedes the two layout
      workarounds a607 had to use). `mps-arena`'s `ArenaSpec` documented "0 =
      that region does not exist" while the planner unconditionally reserved the
      force report (1 024 B), the integration params (40 B) and the force summary
      (64 B) - 1 128 B - and `debug_assert`ed a positive stride plus a modulo, so
      a payload without collider slots or without an event ring could not say
      "none": it had to publish a fake stride (64) at capacity 0. Fixed: only the
      header, the body slots and the command ring are required; collider slots,
      the event ring, the force report, the integration params and the force
      summary are laid out **only when the arena asks for them**. A region with
      capacity 0 (and, for a slot array, stride 0) reserves no bytes, publishes
      offset 0 in the header, and is left out of the region list altogether, so
      no zero stride ever reaches the plan's cut arithmetic (the region is
      skipped, not divided by). Touched: `LayoutSpec::new` / `LayoutSpec::regions`
      (new `take_region` / `push_region` helpers), the header writers for the two
      fixed blocks (inert at offset 0), the collider writers and the event pushes
      (`has_collider_slots` / `has_event_ring` turn them into no-ops / counted
      drops instead of writes into the header at offset 0), `Arena::new` and
      `segment_plan_with` (refuse a spec whose *required* regions have no stride,
      `ArenaSpec::is_layout_describable`), and
      `ArenaSpec::has_force_regions` - the three fixed force-law regions belong
      to the collider side, so an arena flavour that cannot have a collider
      (capacity cap and stride both 0) publishes none of them. `mps-core` asks
      for every region, so its layout is byte-identical: 16/32/64/128 bodies,
      colliders, events, commands still give collider slots @1664, handle map
      @4224, force report @4352, integration params @5376, force summary @5416,
      command ring @5480, event ring @13672 and `size()` = 17 768 B (pinned by
      `the_core_layout_is_byte_identical_to_the_all_regions_layout`). `mps-cosmos`
      now expresses the five absent regions by capacity 0 / stride 0 instead of
      the fake command-slot stride, so its layout returned to the pre-migration
      one: header + body slots + handle map + command ring, `cmd_ring_offset`
      back to 2 240 and `size()` back to 2 752 B for 8 bodies / 8 commands, with
      the collider-slots, event-ring and force-region header words all 0 again
      (mirror test `the_absent_regions_publish_offset_zero`, plus the restored
      exact pin in `arena_ring_base_follows_body_slots_contiguously`). Two stale
      doc comments corrected: the `c_abi` mirror block in `cosmos/src/arena.rs`
      and the module doc of `cosmos/arena_protocol_parity.rs` both still claimed
      the command table exists twice because the crates cannot share a
      definition - both read `mps-arena`'s one definition now (the `c_abi` copy is
      a cbindgen-visible declaration only). `cosmos.h` changed in those comment
      lines only. New mirror tests in `arena/segments.rs`: offset 0 + no bytes at
      capacity 0, the event ring adding exactly its own size, each optional
      region adding its own size and shifting only what follows, the required
      regions staying contiguous with no gaps, and the `mps-core` layout pin
      above. Metrics: `TEST_COUNT` 2 227 -> 2 233 (six new tests); `metrics.rs`
      itself is untouched, so `dump-metrics` still has to run before the commit.
- [x] a609 the third arena accessor: `mps-unsafe`, the `sun.misc.Unsafe`
      surface for hosts that cannot or will not use `java.lang.foreign` (JDK 8,
      Android, or a host that wants no downcall per value). New crate
      `crates/mps-unsafe/`: `src/layout.rs` (the metadata tables - header
      offsets/widths, flag bits, protocol version and shift, command slot
      geometry, segment geometry, and the two body-slot layouts), `src/abi.rs`
      (the five `mps_unsafe_*` entries, each inside a local `guard_status`
      panic barrier modelled on `mps-gpu-abi`, because `mps-arena` is
      dependency-free and has no `ffi_guard`, and this crate must not gain a
      `mps-core` dependency to get one), `build.rs` -> `include/mps_unsafe.h`,
      and the two hand-written Java classes
      `java/org/polaris2023/mps_rigid_body/util/{NativeMemory,SharedArena}.java`.
      `NativeMemory` **moved** out of `xtask/src/gen_java.rs` (it was an inline
      `NATIVE_MEMORY_SOURCE` string nothing ever compiled) and `gen-java` now
      emits both classes with `include_str!`; package and file name are
      unchanged, so the generated value classes keep compiling. `mps-build-common`
      gained `run_cbindgen_standalone` (the existing `run_cbindgen` panics when a
      `SHARED_TYPES` entry is missing, so a header without `Vec3` cannot use it);
      the rest of the invocation is shared. One number, one definition: every
      number `mps-arena` owns is a literal pinned by a `const` assertion in
      `layout.rs` (cbindgen cannot render a cross-crate path into a C macro, the
      same reason `mps-core`'s `c_abi` mirror restates its three), and the two
      payload numbers (`mps-arena` does not own them - they arrive as
      `ArenaSpec` fields) are pinned by `mps-test` instead. Neither body slot
      publishes a rotation, so `BodySlotLayout::quat` is `BODY_SLOT_NO_FIELD` for
      both flavours and each tail adds up to the stride exactly. New mirror
      `crates/mps-test/src/unsafe_/` (`layout.rs`: the tables against
      `mps-arena`, the two body-slot layouts against the real writers - one
      arena per flavour, one body through that crate's own flush path, bytes read
      back at the published offsets, tail sentinels included - and a command
      written at the published offsets draining back through `mps-arena`;
      `abi.rs`: the entries against the tables, an unknown flavour refused, a
      null out-pointer skipped, and the restated status codes pinned to
      `mps-core`'s). Wiring: root `Cargo.toml` member, `mps-test` feature
      `unsafe_` (in `default`), a mirror rule, `-p mps-unsafe` plus the
      `mps_unsafe.h` regenerate-and-diff step in `ci-core.yml`. Metrics:
      `TEST_COUNT` 2 233 -> 2 240 (six new tests plus the mirror rule);
      `metrics.rs` is untouched, so `dump-metrics` still has to run before the
      commit and `guards::verify_metrics_sync` fails until it does.

# Shared-arena joint publication and frame generation (2026-12-09)

Two capabilities the arena was missing: a host could read bodies and colliders
but not the joints that constrain them, and nothing told a reader whether the
slots it had just read belonged to the *same* step. Both land additively.

- [x] a701 the frame-bearing header. `mps-core` publishes 160 bytes (`v3` -> `v4`)
  where it published 128: `frame_generation` (`u64` @128), `joint_count`
  (`u32` @136), `joint_slot_stride` (`u32` @140) and `joint_slots`
  (`u64` @144), i.e. a 152-byte frame-bearing header plus 8 padding bytes so the
  body-slot base stays 8-byte aligned. The first 128 bytes are unchanged and are
  named `REGION_HEADER_BYTES`: the regional header every flavour shares.
  Existence is a *predicate* (`ArenaSpec::has_frame_generation()` =
  `header_size >= FRAME_HEADER_BYTES`), never a write past the header — a
  128-byte-header arena has no such words, and every accessor returns before it
  stores (`begin_frame`/`end_frame`/`joint_count`/`joint_slot_stride`/
  `joint_slots` all check it), so `mps-cosmos` cannot have its body slot 0
  overwritten by a frame counter.
- [x] a702 the joint region is **last**: `LayoutSpec::new` appends it after the
  event ring with the same `take_region`/`push_region` rule the other optional
  regions use, so a payload that starts publishing joints moves no offset a host
  already reads, and a capacity of 0 (with stride 0) reserves no bytes and
  reports offset 0. `mps-cosmos` opts out exactly that way: `max_joints: 0`,
  `joint_slot_stride: 0`, `cosmos.h` zero diff.
- [x] a703 the joint record: 128 bytes, seqlock-guarded like a body slot
  (`generation` odd while writing, even when stable) —
  `0 generation, 8 handle, 16 kind, 20 flags (bit0 enabled, bit1 valid),
  24 body1, 32 body2, 40 anchor1, 64 anchor2, 88 impulse, 112 dof_count,
  116 reserved (zero)`. `flush_joint` / `clear_joint_slot` /
  `finish_joint_flush` take plain numbers only: `mps-arena` still does not know
  what a joint is, and the kind tag, the handle packing and the meaning of the
  impulse stay in the payload crate.
- [x] a704 `flush_all_joints` (mps-core): one record per `ImpulseJointSet::iter()`
  entry — handle (`pack_impulse_joint_handle`), kind (the published
  `JointTypeDesc` numbering, derived from the locked-axes mask: 0 Fixed,
  1 Revolute, 2 Prismatic, 3 Rope, 5 Spherical, 6 Wheel, 7 Generic; `4` Spring is
  never published because a spring joint shares the rope joint's empty mask),
  flags (bit0 `JointEnabled::Enabled`, bit1 added by the writer), body1/body2
  (`pack_rigid_body_handle`, 0 for a world-attached side), the two local joint
  frames as anchors, and `dof_count = 6 - popcount(locked_axes)`. The `impulse`
  field carries the **linear-axis** components only (`impulses[0..3]`; this fork
  stores a joint's impulses as one six-element `SpatialVector` array in 3D, not
  as a `{lin, ang}` struct): the angular-axis components are not published,
  because the approved record has room for one 3-vector. Nothing is invented —
  an axis the solver left alone is whatever the fork stored (zero), and the
  angular half is documented as "not here", not as "zero".
- [x] a705 frame discipline: `world_step`'s arena job now wraps the whole slot
  set in `begin_frame()` / `end_frame()` (odd before the first write, even after
  the last, `Release` stores / `Acquire` loads), so a reader that samples the
  counter, reads its slots and re-reads the same value can never mix two steps.
  The per-slot seqlocks are untouched: the frame counter is the cross-slot
  contract on top, not a replacement.
- [x] a706 tests: the joint region's geometry (last, optional, exactly
  `count * stride`), the 128-byte record's field offsets read back through the
  real writer, the seqlock's even/non-zero idle state and its tail reclaim, the
  frame counter (even when idle, odd while open, strictly increasing, and a
  documented reader loop that cannot observe a torn frame), and a core
  end-to-end `world_step` publishing one revolute joint with the handle, kind,
  bodies and anchors the joint set itself reports. Every expectation the +32-byte
  header and the new region invalidate was updated (`arena_create_and_drop`'s
  `expected_size` and offsets, the `mps-core` layout pin 17 768 -> 2 114 952,
  the four ABI pins in `ffm::arena_compat` / `ffm::version_consistency` /
  `mps-unsafe`'s header table / `unsafe_::layout`), and
  `arena_protocol_parity` now asserts the *shared* words instead of "both
  headers are 128 bytes", which is the one place where the two flavours
  deliberately part company.
  Metrics: `TEST_COUNT` 2 240 -> 2 249 (nine new tests);
  `metrics.rs` is untouched, so `dump-metrics` still has to run before the commit
  and `guards::verify_metrics_sync` fails until it does. `mps-ffm::ABI_VERSION`
  is **not** bumped: the layout change is signalled by `MPS_ARENA_VERSION`
  3 -> 4, and every C addition here is additive.
- [x] a707 the body-slot base is **published**: `mps-arena` writes
  `body_slots_offset` (`OFF_BODY_SLOTS = 152`, width `u64`) in the frame-bearing
  header, so `FRAME_HEADER_BYTES` is 160 (it was 152: a header that carries the
  frame words carries this too). `Arena::body_slots()` reads it and is inert (0)
  wherever the header is too small to hold it, exactly like the frame and joint
  words; `mps-core`'s `MPS_CORE_HEADER_SIZE` stays 160 and now *is* the value the
  header publishes, and `mps-cosmos` publishes nothing (a cosmos host keeps the
  legacy `base = 128`). `mps-unsafe` gained the `HEADER_BODY_SLOTS_OFFSET` row
  (152/8) and `FRAME_HEADER_BYTES = 160`; `SharedArena.java` reads the published
  base in `bodySlotsOffset()` (falling back to the renamed
  `LEGACY_HEADER_BYTES` for a legacy-header arena, a mapping too short to hold
  the word, or a published 0) and `bodySlot(i)` uses it; both READMEs now show
  `a.get(ValueLayout.JAVA_LONG, 152)` instead of the literal 128. The hazard this
  removes: every host derived the base from a hardcoded 128, so a core arena read
  each body slot 32 bytes early with no error at all.
  Tests: the field exists only on a frame-bearing header while offset 152 of a
  128-byte-header arena is still body slot 0's `pos_z`; a core arena publishes
  160 and its first body slot is read back through the published base only; the
  `mps-unsafe` table row matches `OFF_BODY_SLOTS` and `FRAME_HEADER_BYTES`.
  Metrics: `TEST_COUNT` 2 249 -> 2 252 (three new tests); `metrics.rs` is
  untouched, so `dump-metrics` still has to run before the commit and
  `guards::verify_metrics_sync` fails until it does.

## CI cache strategy (2026-12-08, 10 GB quota)

- [x] a711 every `Swatinem/rust-cache` step is registry-only (`cache-targets: false`).
      Caching `target/` is what filled the quota: this workspace `target/debug` is 60.7 GB
      before the action trims it, and one cache step per job across six workflow files made
      more entries than 10 GB can hold. `~/.cargo/registry` is toolchain-independent and two
      orders of magnitude smaller, and fetching it is the part that saves real time.
- [x] a712 the save is gated on the default branch. Pull-request branches used to mint a full
      set of entries that were dead the moment the pull request merged; that was the actual
      leak, not the entry count.
- [x] a713 `_crate.yml` drops `prefix-key` (its only justification was keeping five copies of
      `target/` from evicting each other) and adds `shared-key: cargo-registry`, so the five
      crate workflows share one entry. The nightly and sanitizer jobs deliberately keep separate
      entries: they run a nightly toolchain and a shared key would let one restore the other
      toolchain state.
- [x] a714 `.github/workflows/cache-prune.yml`: weekly plus manual, deletes every entry whose ref
      is not `refs/heads/main` and every default-branch entry older than seven days, printing the
      entry count and total size before and after. Needs only `actions: write`.
- [ ] a715 one-time purge of the entries that already exist: dispatch `cache-prune.yml` once, or
      run `gh cache delete --all` from a checkout with `gh` installed. Until that happens the
      repository is still at the ceiling even though nothing grows it any more.

## Body rotation + body cold region (2026-12-09, arena v5)

A host that wanted a body's orientation had to call back into the engine: the
slot carried position and both velocities and nothing else. And the per-body
fields a per-frame loop almost never reads (mass, damping, gravity scale, locked
axes, the enable/CCD flags) had no home at all. This round appends the rotation
to the hot slot and gives the rarely-read fields their own region, without moving
a single offset a host already reads.

- [x] a801 hot body slot 96 -> 128 bytes: `0 generation, 8 pos xyz, 32 linvel,
  56 angvel, 80 body_type, 84 sleeping, 88 user_data, 96 quat xyzw`. The
  quaternion was **appended**, so every pre-existing offset kept its number and a
  per-frame loop reads 128 bytes per body instead of 96 + one FFI call.
  `flush_body` gained the four components at the end of its parameter list (no
  existing parameter reordered), and `MPS_CORE_BODY_SLOT_STRIDE` is 128.
- [x] a802 the body **cold** region: one 64-byte record per body slot —
  `0 generation, 8 handle, 16 mass, 24 inv_mass, 32 linear_damping,
  40 angular_damping, 48 gravity_scale, 56 locked_axes (u32), 60 flags (bit0
  ccd_enabled, bit1 enabled)` — seqlock-guarded like every other slot.
  `ArenaSpec::body_cold_slot_stride` (0 = absent) plus `has_body_cold()`,
  `LayoutSpec` appends it **last** (after the joint region), `flush_body_cold` /
  `clear_body_cold_slot` / `finish_body_cold_flush` mirror `flush_joint`, and its
  capacity is `max_bodies` rather than a second capacity word. `mps-cosmos` opts
  out with `body_cold_slot_stride: 0`, `cosmos.h` zero diff.
- [x] a803 header 160 -> 176 and `MPS_ARENA_VERSION` 4 -> 5: the two new words
  are `body_cold_slots` (`u64` @160) and `body_cold_slot_stride` (`u32` @168),
  with 4 bytes of padding so the first body slot stays 8-byte aligned. Both new
  accessors are inert when the header is too small to hold them, so a
  128-byte-header arena (`mps-cosmos`) is untouched and keeps publishing 0.
- [x] a804 `flush_all_bodies` (mps-core) publishes the rotation plus the cold
  fields, all read off the body: `rotation()` (x, y, z, w), `mass()`,
  `1 / mass` (0 for a body without mass — the fork exposes no inverse mass),
  `linear_damping()`, `angular_damping()`, `gravity_scale()`,
  `locked_axes().bits()`, `is_ccd_enabled()`, `is_enabled()`. Nothing is
  invented; the only derived value is the inverse mass, which is arithmetic on
  `mass()` and is documented as such.
- [x] a805 `mps-unsafe`: `HEADER_WORDS` 29 -> 31 rows, `FRAME_HEADER_BYTES` /
  `CORE_HEADER_BYTES` 176, `CORE_BODY_SLOT` `quat = 96` / `stride = 128` /
  tail 48, and a new `CORE_BODY_COLD` table (`BodyColdSlotLayout`) with its
  `const _: () = assert!(...)` pinning, exported to C as the
  `CORE_BODY_COLD_*` / `BODY_COLD_FLAG_*` macros. `SharedArena.java` gains
  `rotationOf(int, double[])` and `coldSlot(int)` (both reading the published
  offsets, never a header size) and `VERSION_RIGID_BODY = 5`.
- [x] a806 tests: the quaternion at 96..128 with nothing else moved, the cold
  record's field offsets + even idle generation + out-of-range inertness, the
  cold region last / capacity 0 free / exactly `max_bodies * 64`, the two header
  words present only on a frame-bearing header, an end-to-end `world_step`
  comparing the published rotation bit-exactly (`f64::to_bits`) with the
  `RigidBodySet`'s and the cold `mass` / `inv_mass` with `body.mass()` /
  `1 / mass`, and the `mps-unsafe` hot/cold tables re-checked against the real
  writers.
  Old expectations moved: `MPS_ARENA_VERSION` 4 -> 5, `MPS_CORE_HEADER_SIZE`
  160 -> 176, `MPS_CORE_BODY_SLOT_STRIDE` 96 -> 128, the 16/32/64/128 arena size
  2 114 952 -> 2 116 504 (cmd ring 5 512 -> 6 040, event ring 13 704 -> 14 232,
  joint region 17 800 -> 18 328, cold region at 2 115 480),
  `CORE_BODY_SLOT_TAIL_BYTES` 16 -> 48, `FRAME_HEADER_BYTES` 160 -> 176 in
  `mps-unsafe`, and the four `ffm::*` pins.
  Metrics: `TEST_COUNT` 2 253 -> 2 262-ish (nine new tests); `metrics.rs` is
  untouched, so `dump-metrics` still has to run before the commit and
  `guards::verify_metrics_sync` fails until it does. `mps-ffm::ABI_VERSION` is
  **not** bumped here (the file is out of scope for this round): the layout
  change is signalled by `MPS_ARENA_VERSION` 4 -> 5.
- [x] a807 known follow-up outside this round's file scope:
  `mps-test/src/cosmos/arena_protocol_parity.rs` still pins
  `MPS_CORE_HEADER_SIZE == REGIONAL_HEADER_BYTES + 32`; with the v5 header it is
  `+ 48` (128 + 32 frame/cold words + 8 padding), so that single assertion has to
  be updated by whoever owns that file.

## Fields synced from the fast-interaction frame writer (2026-12-08)

- [x] a721 the branch wrote the half we had judged missing (`7651fd7` + `ae40a69`):
      `WorldDoubleBuffer::write_frame` fills its regions every frame, Java triggers the publish
      through `worldReadData`, and every record is split into a hot part read per frame and a cold
      part read rarely. Their body hot record is 112 B with the quaternion; ours published none.
- [x] a722 taken: the hot/cold field split. Body hot slot 96 -> 128 B with the quaternion appended
      at 96..128 (nothing else moved), plus an optional 64 B cold record per body carrying handle,
      mass, inv_mass, damping, gravity scale, locked axes and the ccd/enabled flags. Arena version
      5, header 176 B, cold region appended last so no earlier offset moves.
- [x] a723 `inv_mass` is the one derived value: the fork exposes `mass()` but no inverse-mass
      accessor, so it is `1 / mass` and a massless body gets 0 rather than infinity. Documented in
      `flush_all_bodies` and pinned from both sides.
- [x] a724 not taken: the double buffer itself. Their publish is host-triggered and their regions
      reallocate when capacity grows, so a host must re-query the address every frame; ours cannot
      be forgotten (it happens inside `world_step`) and publishes stable segment offsets.
- [x] a725 not taken: their per-record `updated` byte. Our per-slot seqlock generation already
      tells a reader whether a slot changed, without a second mechanism.

## Per-body change detection (2026-12-08)

- [x] a731 the hot body slot carries a flags word at +128 (u32, bit0 `BODY_SLOT_FLAG_CHANGED`)
      and the cold record reuses bit2 of the flags it already had (`BODY_COLD_FLAG_CHANGED`).
      Arena version 6, body slot 128 -> 144, header unchanged at 176 with no new word.
- [x] a732 the bit is computed by comparing the payload this flush publishes with the payload the
      slot already holds, which in a single-buffer arena *is* the previous published frame. No
      shadow copy, no second region: one stack buffer serves as both the comparison source and
      the write source, so the two can never drift.
- [x] a733 semantics, documented in the header, `flush_body` and both READMEs: "differs from the
      frame published immediately before this one". Returning to a payload an older frame carried
      is still a change; a reader must not treat the bit as "the body moved".
- [x] a734 the same information for collider slots is not published yet. A collider record has no
      flags word, and adding one moves the collider stride again; wait until a host actually asks.
      Closed by b801 (arena version 7).
- [x] a735 the joint record could carry it too, in its `flags` word (bit2 is free). Not done:
      joints are published through the same frame window, so a host can already compare its own
      copy per frame, and the joint record is the one place where the field budget is tight.
      Closed by b802: bit2 of the existing word, no new bytes.

## Collider and joint change detection, and the explicit collider side (2026-12-08)

Arena version 7. The body side has had a change bit since v6; this round finishes the story for
the other two record families and makes the one implicit layout rule explicit.

- [x] b801 the collider slot gets a `flags` word. `COLLIDER_SLOT_STRIDE` 80 -> 96, `flags` at
      `80..84` (`COLLIDER_SLOT_FLAG_CHANGED`, bit0), reserved `84..96` published as zero on every
      flush. Every pre-existing collider field keeps its offset. `mps-core` publishes
      `MPS_CORE_COLLIDER_SLOT_STRIDE = 96` (and keeps `COLLIDER_SLOT_STRIDE` as the same value).
- [x] b802 the joint record gets bit2 (`JOINT_FLAG_CHANGED`) in the flags word it already had, so
      the record stays 128 bytes and its reserved tail stays zero.
- [x] b803 the comparison is not a second implementation. `mps-arena`'s `holes` module now has one
      `SlotPayload` plan (payload start, flags offset, record size), one `payload_differs` and one
      `publish_slot`; the body hot slot, the body cold record, the collider slot and the joint
      record are four instances of it, and the body path's helpers kept their call shape.
- [x] b804 `ArenaSpec::collider_side` states explicitly whether a flavour has a collider side, and
      `has_force_regions()` reads it instead of deriving the answer from
      `max_colliders != 0 && collider_slot_stride != 0`. Core passes `true`, cosmos `false`, and
      the region sets stay identical to before for both. The two cases the derivation could not
      express are now testable: a spec with a non-zero collider cap but no collider side lays out
      no force regions, and a flavour with the side but zero creation colliders still lays them out.
- [x] b805 metadata: `mps-unsafe` publishes the collider stride / flags offset / changed bit and
      the joint flags word (enabled, valid, changed), pinned to `mps-arena` in a `const` block and
      to `mps-core` in the mirror. The crate publishes no collider-record *table* (no
      `ColliderSlotLayout`), and this round did not invent one. `SharedArena.java` moved to
      `VERSION_RIGID_BODY = 7` and gained `colliderChanged(int)`.
- [x] b806 version: `MPS_ARENA_VERSION` 6 -> 7 and every pin that tracks it. Cosmos's
      `ARENA_VERSION` stays 4 and `cosmos.h` stays byte-identical — that flavour has no collider
      side, so none of its strides moved.
- [ ] b807 open: a host that wants to skip collider re-upload pays one seqlock read per collider
      per frame; there is no "any collider changed" aggregate word yet.

## Access-mode bundle: optional libraries next to the host (2026-12-08)

A deployment now extends the host library by *shipping files next to it*, the way the GPU stack
loads backends: `mps` alone is the classic FFI read-back, `mps` + `mps-arena` is arena mode,
`mps` + `mps-unsafe` is Unsafe mode. The host probes, refuses mismatches and reports one state per
mode instead of choosing at build time.

- [x] c901 the contract crate `mps-mode-abi` (zero dependencies, like `mps-gpu-abi`): one
      `#[repr(C)] ModeDescriptor` (48 bytes), the `MPS_MODE` magic, mode ids 1/2 with 3.. reserved,
      the `mps_mode_descriptor_v1` symbol name, five `DESCRIPTOR_*` status codes and one pure
      `check_descriptor`. A descriptor whose `abi_version` is newer than `MODE_ABI_VERSION` is
      refused, never reinterpreted.
- [x] c902 both optional libraries export the handshake and nothing else: `mps-arena` and
      `mps-unsafe` publish a `static` descriptor (`arena`, `unsafe`, contract version 1) behind
      `mps_mode_descriptor_v1`. Both became `["rlib", "cdylib"]`; nothing is gated on `crate-type`.
- [x] c903 the probe lives in `mps-jni::modes`: candidate names in both spellings, host-library
      directory first (`GetModuleHandleExW` / `dladdr`, not `current_exe`), then `MPS_MODE_PATH`,
      then nothing. Loaded libraries are held in the report's `OnceLock` for the process lifetime,
      because a host holds a pointer into them.
- [x] c904 the Java surface is additive: `modesEnabled()`, `modeAvailable(int)`,
      `modeContractVersion(int)`. `metrics.rs`'s `JNI_METHOD_COUNT` moves 854 -> 857.
- [x] c905 one global symbol cannot be defined twice in one link unit: two `rlib`s that both
      export `mps_mode_descriptor_v1` fail to link, and `mps-test` links both mode crates. The
      export is therefore behind an on-by-default `mode-bundle` feature (a shipped `cdylib` always
      has it), `mps-test` consumes `mps-unsafe` with `default-features = false`, and reads the same
      descriptor through `mode_descriptor()`. Nothing is conditional on `crate-type`.
- [x] c906 `mps-unsafe`'s export returns `*const c_void` rather than `*const ModeDescriptor`,
      because cbindgen emits every `no_mangle` function into `mps_unsafe.h` and cannot see a type
      from another crate: the typed spelling would publish a declaration whose type is declared
      nowhere, and CI compiles that header as C11. Same ABI; `mps-arena` keeps the typed signature
      (it generates no header). Restoring the typed signature needs one `export.exclude` entry in
      `crates/mps-unsafe/cbindgen.toml`, which this round was not allowed to touch.
- [x] c907 closed: `cargo test --workspace` unifies features across the selected packages, so
      `mps-unsafe`'s export comes back on and the test binary hits the duplicate symbol. CI and the
      documented workflow use `cargo test -p mps-test`, which does not. Fixing it needs either a
      per-target export or the symbols to differ per mode. d004 took the second route (one
      descriptor symbol per mode), and the link-level check now passes: verified by
      `cargo test --workspace --exclude mps-web --lib --no-run` on 2026-12-13.
- [ ] c908 open: the probe's positive path is verified by building the two `cdylib`s and running
      the report against them; no `mps-test` assertion requires a real mode library to be present,
      because a test that shipped its own fixture would test the fixture.

## Access-mode bundle, second pass: one descriptor symbol per mode (2026-12-08)

The bundle's single global symbol was a design compromise: two mode libraries that both define it
cannot be linked into one binary (`LNK2005`), so the export had to hide behind a Cargo feature, and
that feature broke `cargo test --workspace` through feature unification. Each mode now names its own
symbol, which removes the collision instead of hiding it.

- [x] d001 `mps-mode-abi`: `DESCRIPTOR_SYMBOL` is replaced by `ARENA_DESCRIPTOR_SYMBOL`
      (`mps_arena_mode_descriptor_v1`) and `UNSAFE_DESCRIPTOR_SYMBOL`
      (`mps_unsafe_mode_descriptor_v1`), plus `descriptor_symbol(mode)`, which returns `None` for an
      unknown mode id. Supersedes c901's single name.
- [x] d002 both crates export their own name unconditionally: the `mode-bundle` feature and its
      `#[cfg]` gate are gone. `mps-unsafe`'s export is typed `*const ModeDescriptor` again, and
      `mps_unsafe.h` loses the `const void *mps_mode_descriptor_v1(void);` declaration through one
      `[export] exclude` entry (cbindgen cannot name another crate's type). Closes c902, c905, c906.
- [x] d003 the probe resolves `descriptor_symbol(mode)` for the mode it is probing; the search
      order, the `GetModuleHandleExW` / `dladdr` anchors, the `OnceLock` and the Java surface are
      unchanged.
- [x] d004 `mps-test` drops `default-features = false` and calls both exported functions; one new
      assertion pins that the two symbol names are distinct and that neither names the other mode.
      Closes c907: `cargo test --workspace --exclude mps-web --lib` now links and runs.
- [ ] d005 open: `mps_unsafe.dll` also exports `mps_arena_mode_descriptor_v1`, because a Rust
      `cdylib` exports the `no_mangle` items of the `rlib`s it links and `mps-unsafe` links
      `mps-arena`. Harmless for the probe (each file is asked only for its own mode's symbol, and
      `check_descriptor` refuses a mismatched mode), but a copy of `mps-unsafe.dll` renamed to
      `mps-arena.dll` would be accepted as arena mode by its descriptor. Hiding one symbol from one
      cdylib needs a per-target export list, which stable Rust does not have.
- [x] d006 open: `metrics.rs` is stale for this whole bundle (`TEST_COUNT` 2273 -> 2290,
      `JNI_METHOD_COUNT` 854 -> 857); the coordinator regenerates it with `cargo run -p xtask --
      dump-metrics`.
## Strippable shared-memory arena: build-time removal (2026-12-08)

The bundle's first half was run time only: `mps` shipped the arena publisher
unconditionally and negotiated at load whether a mode *library* was present. That
answered "is the file next to me" and never "does this binary carry the code", so
a deployment had no way to ship a host that does not carry it. This round makes
the implementation optional in the build.

- [x] e001 `mps-core`'s `arena` feature (added to `default`, so every existing
      build is the same configuration it was) makes `mps-arena` optional and
      gates `rapier::shared_arena`; the world's arena field, the command-drain
      work buffers, the drain block and both flush call sites follow the same
      gate.
- [x] e002 the fifteen `world_*arena*` entries keep their exact symbols,
      parameters and returns in both configurations. Feature off:
      `Bool::FALSE` plus `ERR_UNSUPPORTED` for `world_create_shared_arena`, a
      no-op that reports `ERR_UNSUPPORTED` for the two `void` entries, and `0`
      for the integer and pointer accessors (`..._segment_body_base` and
      `..._handle_base` answer `0`, not `u32::MAX`, which stays reserved for
      "this segment holds no body slot"). No `world_*arena*` entry returns a
      struct, so the "zeroed struct" case does not arise.
- [x] e003 `rapier::world::arena_compiled()` is the one source of truth for the
      build fact. `mps-ffm` publishes it as the additive probe
      `abi_supports_arena()`, and `mps-jni`'s mode report asks `mps-core`
      instead of repeating the `cfg`.
- [x] e004 mode availability is *compiled in* AND *library present*: a per-mode
      `compiled` flag on the report, `RESOLUTION_NOT_COMPILED` (7) for "the file
      is there, this host was not built with it", and no `dlopen` in that case.
      Both bundle modes follow the same flag because both are views of one
      arena.
- [x] e005 measured, not asserted: `cargo build -p mps-jni --release`
      9,242,624 bytes against 9,191,936 with `--no-default-features`
      (-50,688 bytes, about 0.55 %); the dev profile goes 17,486,848 -> 17,419,776
      (-67,072 bytes). The `mps-arena` protocol crate stays linked because
      `mps-cosmos` has an arena of its own, so the delta is `mps-core`'s own copy
      of the implementation only.
- [x] e006 `ci-core.yml` gains a `stripped` job: `clippy -D warnings` on
      `mps-core --no-default-features`, the `mps-jni` host build without default
      features, and an `nm -D` check that all fifteen entries plus
      `abi_supports_arena` are still exported.
- [x] e007 the library **executes** the publisher. Contract v2
      (`mps_mode_abi::publish`) makes publication record-driven: the host fills a
      stream of `MpsBodySlotV1` records through the `MpsPublisherHostV1` vtable
      (`frame_begin` / `frame_end` / `body_count` / `body_slot`), and `mps-arena`
      exports one entry, `mps_arena_publish_frame_v1(arena, arena_bytes, &config,
      &host, ctx)`, which runs a whole frame: it addresses the slots from
      `MpsPublisherConfigV1` (`header_bytes`, `body_slot_stride`, `flags_offset`,
      `frame_generation_offset`, `body_count_offset`), builds the payload words in
      the slot's own order, publishes each slot through the shared `publish_slot`
      (seqlock window, computed changed bit), writes the count and reclaims
      `[active .. previous)` the way `finish_body_flush` does, and moves the frame
      counter. The library never sees `PhysicsWorld`; the provider that fills the
      records lives in `mps-core::rapier::shared_arena::payload` and is the only
      place a `RigidBodySet` is turned into records. The record's opaque 160-byte
      tail fills the slot's *unmodelled* region on **both** sides of the flags
      word, which is how the rigid-body flavour carries its orientation (32 bytes)
      and why the bytes come out identical to the in-tree writer's.
      Proof rather than claim: `mps-test/src/rapier/shared_arena.rs` publishes the
      same world twice - `flush_all_bodies` in-tree and
      `publish_body_slots_through_library` - and asserts the whole body-slot region
      is byte-identical (and `f64::to_bits` per pose word) over three frames, the
      last of which shrinks the body set so the reclaim tail is compared; a second
      test asserts the changed bit agrees on both paths for a moving and a
      quiescent body. The feature `arena-library-publisher` (off by default)
      switches `world_step`'s publication call site to the library; the default
      build publishes exactly the bytes it published before.
- [ ] e007b **not** in the contract yet, and therefore still host-side: the
      collider records, the joint records, the body cold records, the body handle
      map, the event ring, the force-report regions and the integration
      parameters. A stripped host still publishes those itself (it still owns
      `ColliderSet` / `ImpulseJointSet`), so "the library executes the publisher"
      is true for the hot body slots and the body count only - **not** full
      parity. Consequence in the delegate build: `PUBLICATION_WINDOWS_PER_STEP` is
      2 (the library's window for the hot slots, then the host's for the rest)
      where the default build has 1, so a host reader that wants both kinds of
      region must read them across the two windows.
- [ ] e007c the entry addresses **one contiguous mapping**. A segmented arena is
      refused with `PUBLISH_SPLIT_LAYOUT` before the call, and the delegate build
      falls back to the in-tree writer for it. A later contract would carry the
      segment table.
- [ ] e007d the contract is the rigid-body slot's **prefix**: seqlock generation
      at 0, position and both velocities at 8..80, kind/sleep at 80..88,
      `user_data` at 88..96. The cosmos record is also 256 bytes with its flags
      word at 152, but it keeps a handle at `0..8` and orders its fields
      differently, so it is not published through this driver; the straddling tail
      rule is tested against that geometry, and a cosmos record order would need
      its own rule (or its own prefix description) in a later revision.
- [ ] e007e the configuration does not carry the arena magic or layout version,
      so the entry writes into the buffer the host names. Every write is bounded
      by `arena_bytes` and by the header's own `max_bodies` word (both checked
      before the first store), but the identity of the buffer is the host's
      assertion - a candidate additive field for the next revision.
- [x] e007f `crates/mps-web/src/metrics.rs` was **not** regenerated: `dump-metrics`
      is outside this change's write scope. The published `TEST_COUNT` (2334) is
      behind the source count (2360), so `guards::verify_metrics_sync` fails until
      it is re-run; 21 of the 26 new tests are this round's (12 in
      `arena/publish`, 7 in `mode_abi/publish`, 2 in `rapier/shared_arena`).
- [x] e007g contract **version 3** carries the collider records and the joint
      records as well, so the library publishes bodies, then colliders, then joints,
      then the three counts, and closes the frame - one frame window, so a reader
      sees either the whole step or none of it. `MpsColliderSlotV1` (112 bytes:
      `index`, the host's flags word, `tail_len`, a reserved word, a 96-byte tail)
      and `MpsJointSlotV1` (144 bytes: the same shape with a 128-byte tail) are the
      records. Neither slot has a `user_data` word, so neither record has one: the
      collider's parent index and the joint's handle travel *inside* the tail, and
      the library writes **no** word of either region. That is why their tails start
      at the byte behind the seqlock generation (offset 8) and fill the slot across
      its flags word, exactly like a body tail does. `MpsPublisherConfigV1` grew one
      `(base: u64, stride, flags_offset, count_offset, capacity)` block per region
      behind version 2's reserved tail and `MpsPublisherHostV1` grew the four
      matching callbacks behind its own, and `PUBLISHER_ABI_VERSION` moved 2 -> 3 so
      a version-2 host is refused instead of being read as a longer struct than it
      passed. Every version-2 field keeps its offset (the config went 48 -> 112
      bytes, the vtable 48 -> 96). A **zero stride** means "no such region", which
      is why a body-only configuration publishes exactly the version-2 frame - and
      the untouched body tests are that proof. A declared region without its two
      callbacks is `PUBLISH_BAD_CONFIG`, a tail the slot cannot hold is
      `PUBLISH_BAD_RECORD`, and a frame that stops publishes no count at all.
- [x] e007h the parity of the two new regions is proven, not asserted. In
      `mps-test/src/arena/publish.rs` the whole collider region and the whole joint
      region written by `Arena::flush_collider` / `Arena::flush_joint` are compared
      byte for byte with the same records published through the entry, and both
      changed bits are checked (set on the frame that moves a record, clear on the
      frame after). In `mps-test/src/rapier/shared_arena.rs` the same is done for a
      whole world - three colliders (one carrying its own friction, restitution,
      density, event and group words, one a sensor, one attached to a body) and a
      revolute joint - comparing `world_step`'s in-tree regions with
      `publish_world_slots_through_library`'s, over three frames, the last of which
      removes a collider and a joint so the reclaim tails are compared too. The
      field tables are shared now: `collider_fields` and `joint_fields` in
      `mps-core`'s payload module are what the in-tree flush loops *and* the record
      fillers read, so the two paths cannot drift field by field.
- [ ] e007i still host-side, and therefore still a second publication window in the
      delegate build: the body cold records, the body handle map, the event ring, the
      force-report regions and the integration parameters. `world_step`'s delegate
      call site lives in `world.rs`, which was outside this round's write scope, so
      it still calls the body-only entry and keeps flushing colliders and joints
      in-tree; `SharedPhysicsArena::publish_world_slots_through_library` is the entry
      that publishes all three regions in one window, and it is what the new tests
      drive. Moving that call site is a separate change with its own proof.
- [x] e007j `crates/mps-web/src/metrics.rs` still needs a `dump-metrics` run after
      this round: 11 tests were added (8 in `arena/publish`, 3 in
      `rapier/shared_arena`), and regenerating that generated file is outside this
      change's write scope.

## One Java declaration list (2026-12-09)

- [x] f001 the seven `MPSNative.java` files were complete smoke programs, not declaration copies
      (split in f007): each kept its own `main` and its own subset of natives. Generating the whole
      file was never the right move and was not attempted.
- [x] f002 they had not drifted either: the pre-existing guard compared full signatures and passed
      for all 185 declarations. The defect was structural (two parsers of the same macro surface and
      no canonical list), so the round produced the structure rather than a repair.
- [x] f003 `xtask gen-java-natives` parses `jni!` / `jni_e_c` / `jni_space!` into one canonical
      declaration list (856 from 856 invocations, 19 multi-line, zero unparsed) and writes it to
      `target/javagen/MPSNative.natives.java`; the mirror guard includes the same parser through
      `#[path]` so there is one implementation and two consumers.
- [x] f004 the guard asserts full-signature agreement per fixture (return type and ordered parameter
      types, not names), no duplicate declaration inside a fixture, and an empty unparsed list. It
      was proven alive by changing one parameter type and reading the failure, then restoring the
      file hash.
- [x] f005 the published `JNI_METHOD_COUNT` was one too high (857 against 856 real): both the xtask
      counter and the guard counter excluded the `jni!(@` and `jni_e_c(@` helper arms but not the
      `jni_space!(@` one, so the helper arm in macros.rs counted as a method. Both fixed, and the
      guard now states that the two recounts must agree because they are compared through the
      metrics.
- [x] f007 the single-file fixtures are split in two, per scenario, in the same package and
      directory: `MPSNative.java` holds the package line, the class javadoc, `public final class
      MPSNative`, its private constructor and the `public static native` declarations and nothing
      else; `MPSTest.java` holds `check`, `main`, every helper and every constant, plus
      `import static org.polaris2023.mps.MPSNative.*;` so the unqualified native calls still
      compile. The entry point is therefore `org.polaris2023.mps.MPSTest`.
- [x] f008 the declarations cannot move out of a class named exactly `MPSNative` in package
      `org.polaris2023.mps`: the exported symbol is `Java_<package>_MPSNative_<method>`, i.e. the
      package and the class name *are* half of every symbol, so renaming or relocating that class
      would leave all 185 declarations unresolved at `System.load` time. The split is what makes the
      declaration file pure, not a change of the declaring class.
- [x] f009 the mirror guard keeps comparing full signatures and gains the two structural facts the
      split creates: every scenario has an `MPSTest.java` that declares `public static void main`,
      and every `MPSNative.java` declares at least one native while declaring no `main`. A missing
      or empty half is a failure, not a skip. Proven alive by renaming one `main` and by removing
      one `MPSTest.java` (each fails with the scenario named), then restoring both.
- [x] f010 the callers moved with the split: `ci-jni` compiles both files per scenario and runs
      `org.polaris2023.mps.MPSTest`, both READMEs show `MPSNative.java` = declarations /
      `MPSTest.java` = program and run `MPSTest`, and the `gen_java_natives` module doc no longer
      calls the declaration files smoke programs.

# Planet atmospheres beside the Earth standard (2026-12-09)

Goal: drag on more than one planet, with the honesty about what each model is kept
in the code rather than in a commit message.

- [x] g001 `AtmosphereModel::{Earth, Mars, Titan, Jupiter}` in
      `mps_formula::spaceflight::perturbation`, with `density(altitude)`,
      `datum`/`composition`/`source`/`valid_altitude_range_m` and
      `from_body_name`. `Earth` *is* `standard_atmosphere_density`, so the
      published standard keeps its meaning bit for bit.
- [x] g002 Mars and Titan are isothermal layers **fitted to (surface pressure,
      scale height)**, labelled as such: the NASA Mars Fact Sheet surface state
      (6.36 mbar, 214 K, 43.49 kg/kmol, 3.73 m/s^2) and Titan's published surface
      state (1.5 bar, ~94 K, 27.30 kg/kmol, 1.354 m/s^2). Jupiter is a two-layer
      fit anchored on the 1-bar level (165 K, 0.16 kg/m^3, 23.12 m/s^2 equatorial)
      plus the published 10-bar level 90 km below it (~340 K).
- [x] g003 the cosmos selector dispatches on the central body's name, so a Mars
      scene flies the Mars profile with no new world setting and no C ABI change;
      `atmosphere_density_at_model_planet(_with)` forces the planet explicitly.
      The body row still scales the profile (`surface_density / datum_density`),
      exactly the rule Earth has always used.
- [x] g004 tests: datum values against each source, Earth bit-identical through the
      selector over 2001 altitudes, monotone + handover continuity (Jupiter's datum
      seam residual is 2.2e-11), Jupiter's 1-bar datum behaviour above and below,
      the clamp/extrapolate policy, and the Mars-vs-Earth drag ratio in a real
      world plus the unset world's bit-identical density.
- [ ] g005 no tabulated tail for any of the three, so each model continues the top
      scale height above its ceiling instead (documented extrapolation). The
      **mechanism is now in place** and only the data is still missing:
      `PlanetAtmosphere::tail` is a `&'static [TailPoint]` plus
      `tail_handover_altitude_m`, log-linearly interpolated above its first point
      (last segment's log slope continued above the top, analytic layers still
      governing below); the US76 upper table and a planet tail share the one
      interpolation; `tail: &[]` is a first-class state that stays bit-for-bit the
      old fit (a test sweeps `f64::to_bits`); and `AtmosphereModel::tail_is_present()`
      / `source()` report which row is table-backed. Filling a row is therefore a
      **data-only change** - the acceptable sources are a Mars-GRAM (or Mars
      standard-atmosphere) table, the HASI entry profile for Titan, and a
      1-bar-referenced Jupiter/GRC profile, each cited line by line. Titan above
      200 km stays wrong by orders of magnitude and must not be used for orbital
      drag until its table lands.
- [x] g006 **landed**: the model waits on the perturbation context both engine paths carry, so the additive `cosmos_world_set_atmosphere_model` reaches the injection path and the explicit integrator alike; unset means "infer from the central body" and is bit-identical, which a test pins. Was: a **world-level** planet override (`set_atmosphere_model` + a field on
      `CosmosWorld` + an additive `cosmos_world_set_atmosphere_model`) needs a
      new field on `AccelContext` or `PerturbationConfig`. Both are constructed
      with exhaustive literals in `crates/mps-test/src/cosmos/{world,integrator}.rs`
      and `crates/mps-jni/src/cosmos/state/world.rs`, so it cannot land without
      touching those files; the name dispatch already covers every scene whose
      central body is the planet it flies.
- [x] g007 **landed**: `MARS_SURFACE_DENSITY` and `MARS_SCALE_HEIGHT` are now derived from `MARS_ATMOSPHERE` instead of written out, so the row scaling is exactly 1.0 and the two cannot drift apart again. Was: the shipped Mars row (`surface_density = 0.020`, `scale_height = 11 100`)
      is inside the fact sheet's 0.016 +/- 0.006 scatter but 29 % above the model's
      datum (0.01555 kg/m^3), which the row scaling carries into every Mars drag
      number. Aligning it is a `celestial_data` edit, outside this round.
## Body removal and the flight C ABI (2026-12-09)

Goal: close the two functional holes on the cosmos C surface — a host could insert a
body but never take one out, and the whole `crate::flight` layer had no C ABI. Additive
only: new symbols and new structs, no published name or parameter touched.

- [x] h001 `CosmosWorld::remove_body(handle) -> bool` is the single per-body teardown;
      `cosmos_world_remove_body(world, body) -> u8` publishes it (`1` removed / `0`
      refused, `ERR_NOT_FOUND` in the thread-local slot for a stale, out-of-range or
      `0`-sentinel handle), and `cosmos_world_body_count(world) -> u32` is its companion
      (the dynamic count alone misses a removed fixed body).
- [x] h002 there was **no** existing per-body teardown to reuse: `domain_unload`
      deliberately keeps its bodies (freeze + cache) and `domain_store` only archives
      them, so the only pre-existing "cut a body out of the world" code was the
      whole-world reset in `restore_world_in_place`. The two helpers that were written
      for exactly this case and had no caller were reused instead:
      `FrameScope::forget` (in-frame state, declared body class, framed-handle list) and
      `RadioWorld::remove_reflector`.
- [x] h003 the rest of the teardown: the Rapier body (and attached colliders), its
      n-body point mass (so its gravity stops), its per-slot tables (`perturbations`,
      `kahan_state`, the two arena command caches) because Rapier reuses the slot
      number, and its entry in every **unloaded domain's cache** — that one is new
      (`DomainRegistry::forget_body`), and without it `domain_load` would write the
      removed body's state into whichever body inherits its slot.
- [x] h004 the shared arena is re-flushed by the removal itself, through the single
      `flush_shared_arena` path `step` now uses too, so the host's zero-copy reader sees
      the removal without waiting for a step: the slots compact, the header body count
      drops, and the vacated slot reads generation 0 (the host's "empty slot").
- [x] h005 `crate::flight::controller` (`FlightConfig`, `FlightController`,
      `FlightReport`, `ConstantAtmosphere`, `trim_converged`) is the stateful handle the
      ABI needed; it computes nothing on its own — it holds the rotor / step /
      environment configuration and the pilot controls, and forwards every number to
      `total_forces_and_moments`, `simulate_one_step` and `Trimmer::trim`.
- [x] h006 the C surface: `cosmos_flight_controller_create/destroy/exists`,
      `cosmos_flight_set_controls/controls_out`, `cosmos_flight_evaluate`,
      `cosmos_flight_step`, `cosmos_flight_trim_hover/trim_level`, with five new
      `#[repr(C)]` structs. Every entry is inside `ffi_guard`, validates finiteness and
      domain, and names its error codes. A controller dies with its body.
- [x] h007 `Trimmer::trim` returns `Ok` with its **last iterate** when the iteration
      budget runs out, so "answered" and "converged" are two different facts: the trim
      entries compare the residual against the solver's own stop tolerance
      (`controller::trim_converged`) and answer `ERR_UNSUPPORTED` with the best answer
      and its residual filled in, instead of claiming convergence.
- [x] h010 **landed**: the anti-torque force now comes from the boom lever arm (`CosmosFlightConfig::tail_boom`, validated finite and positive), hover trim converges inside its tolerance and answers `ERR_OK`, and the moment cancelling the main-rotor torque is pinned by a test. Was: the tail rotor's anti-torque thrust is derived as `torque / tail_radius`,
      which turns the main-rotor torque into a multi-kN lateral force; no collective can
      cancel it, so the hover trim lands at a residual of a few m/s^2 instead of below
      its 1e-4 tolerance. The ABI publishes that residual rather than hiding it. Whether
      the tail model should divide by the boom lever arm instead is a physics decision
      outside this round.
- [ ] h011 **not exported**: an arena command kind for body removal. The command ring is
      a shared wire protocol (`mps-arena`) spoken by mps-core as well, so adding a kind
      there is a cross-crate protocol version bump, not a cosmos addition.

## Cosmos arena reaches parity: frame generation and a changed bit (2026-12-09)

The core arena gained a cross-slot frame generation and per-record changed bits over the last two
days; the cosmos arena, which is where a host reads *more* bodies per frame, still had only the
per-slot seqlock and no way to tell a re-render from a re-read.

- [x] i001 layout version 5 publishes both words **inside the sizes version 4 already had**, so no
      offset a host reads moves and neither the header nor the slot grows: the generation takes
      header word `112` (the regional header reserves it for this flavour's collider-slot base, and
      cosmos has no collider side at all) and the changed bit takes slot word `152`, the first word
      of the alignment padding v3 left between the domain edge exponent and the domain index.
      `156..160` stays reserved and is published as zero on every flush.
- [x] i002 the discipline is core's: `begin_frame` makes the generation odd before the first slot
      write, `end_frame` makes it even after the header count is published, and `| 1` / `& !1` keep
      the marker honest if a caller mis-sequences the pair. The flush opens the window with a guard
      so a panic cannot leave the arena claiming stability.
- [x] i003 the changed bit reuses `mps_arena::holes` itself rather than a second comparison:
      `SlotPayload`, `publish_slot`, `push_wide` and `push_narrow` became `pub` (visibility and docs
      only; the core records go through them unchanged) and cosmos describes its record with one
      `SlotPayload::new(8, 152, 256)`.
- [x] i004 the bit covers the whole record, so a block-tail change with an identical pose still sets
      it; a never-published slot reports `0`; a body returning to a payload two frames back is a
      change because the comparison is against the immediately previous frame. Prove-by-mutation:
      forcing the bit on fails five of the six new tests, the frame-generation one correctly
      excepted.
- [x] i005 the Java accessor (`mps-unsafe`'s `SharedArena`) was **not** core-only after all: it is
      flavour-aware, so it had to speak v5 or it would refuse a cosmos arena outright. It now carries
      `VERSION_COSMOS = 5`, reads the changed bit at the cosmos flags offset `152` instead of reporting
      the flavour as "no flags word", and gained `frameGeneration()` plus the two per-flavour
      generation offsets. The `unsafe_::layout` guard is what caught the stale version.
- [x] i006 there is no cosmos **smoke fixture** yet that reads the generation and the bit from
      mapped memory the way a renderer would; the Rust mirror drives the writer side only.
      Done: `crates/mps-test/java/cosmos-arena-read/` reads the header through the published
      offsets, brackets every per-slot read set with a generation pair, and proves the changed
      bit (set for a body that moved, clear on the quiescent frame after) plus the empty-slot
      `0` and the version `5`, all through `System.load` on the real cdylib.

## Atmosphere tables: what a real browser search actually found (2026-12-09)

The three missing tail tables were hunted with a real headless Chrome (Selenium 4.54, Chrome 158),
not with the in-process search that was returning HTTP 401. The result is one usable published model
and two honest negatives, recorded here so nobody repeats the search.

**What worked.** NASA Glenn's "Mars Atmosphere Model" page was read in full and its curve fits
transcribed verbatim: two lapse-rate zones (`-31 - 0.000998 h` below 7000 m, `-23.4 - 0.00222 h`
above), one pressure law (`0.699 exp(-0.00009 h)` kPa), and `rho = p / (0.1921 (T + 273.1))`, fitted
to Mars Global Surveyor measurements from April 1996. That is a real citation with real equations, and
it is now used as an **independent cross-check** of `MARS_ATMOSPHERE` - `the_mars_model_agrees_with_
the_published_nasa_grc_curve_fit` pins the two within 6 % over 0..7 km (they agree to 3.5 % at the
surface and well under 1 % by 7 km). It is a cross-check, not data: the row stays the fit it was.

**What did not work, and why.**

- `en.wikipedia.org` "Atmosphere of Titan" / "of Mars" / "of Jupiter": fetched as **wikitext** through
  the MediaWiki API to avoid collapsible-template DOM tricks. None of the three has a density-versus-
  altitude table; the Titan article does not contain the word "density" once.
- `braeunig.us` "Properties of Standard Atmosphere": real tables, but Earth only (US76 SI plus
  MSISE-90). Its planet pages do not exist.
- DuckDuckGo HTML and lite endpoints: bot challenge ("Select all squares containing a duck"). Mojeek:
  connection closed. Bing: returns a translate-result page with three unrelated hits. Brave Search:
  works, and was the only engine that returned usable URLs, but nothing it surfaced has the tables.
- NASA NTRS document API: rejects the query shape with `400 x_content_parse_exception`.

**What this means for the item.** A published Titan density table and a 1-bar-referenced Jupiter table
are behind paywalls or PDFs: the HASI entry profile lives in Fulchignoni et al. 2005 (Nature) and the
GRC/engineering Jupiter profiles in technical reports. Extracting either needs PDF text extraction
(a NTRS document id first, then `pypdf`), which is a separate round with a specific document chosen
by a human. Until then `tail: &[]` stays and the Titan >200 km warning stays.

# Arena index map (2026-12-09)

- [x] a001 mps-core `world_step` rebuilds `arena_idx_map` from `bodies.iter()` only when
      `shared_arena` is present and `pending_command_count() != 0`. A same-length
      remove-then-insert must not reuse a map keyed off `bodies.len()`.
- [x] a002 `FrameWorkBuffers::arena_idx_map_body_count` is the body count recorded at that
      rebuild, not a skip key. The field comment that still said the step skips the
      rebuild when the count is unchanged was corrected.

# Force-queue integration coverage (2026-12-10)

The consumer (`rigid_body_consume_force_queue`) is already wrapped in `ffi_guard`.
The mirror only proved header/tail/bitmap bookkeeping. These tests close the
Java-side contract without touching the published C ABI:

- [x] f001 Java-side replay: one recorded producer log (enqueue, O(1) cancel,
      paused skip, then drain) applied twice must leave the same user force.
- [x] f002 multi-threaded producer/consumer: one producer thread publishes slots,
      one consumer thread drains them, over several capacity wraps.
- [x] f003 generation counter wrap: the producer counter passes `u64::MAX` and
      the second cycle still applies a finite force (ABA token, not a cursor).
- [x] f004 torque-only (stride 7, zero force) versus force-only (stride 6):
      user force and, after one step, angular velocity separate the two.
- [x] f005 proptest-style replay: a deterministic xorshift stream of stride,
      cancel and pause choices replays to the same user force twice.
- [x] f006 ffi_guard: a panicking consumer body returns `ERR_INTERNAL` and
      writes the thread-local "internal panic" slot.

# Full-project scan, eight read-only agents (2026-12-10)

Eight parallel read-only agents swept the whole workspace (19 crates, 775 Rust files)
across formula, core, cosmos, JNI/ABI, GPU, tests/CI, web/docs and a strategic pass;
the full report with per-item evidence lives outside the tree in
`target/mps-full-scan-report.md`. Two of the worst findings were re-verified by
reading the sources: the `isaac_newton` copy loses the monopole term, and the README
scale tables have drifted from `metrics.rs`. Items that overlap existing plans in this
file (p302/p303/p305, archive v5, J3/PN re-derivation, per-world `GLOBAL_TABLES`,
criterion, the GPU fixture backend, the handle lookup audit) are deliberately **not**
repeated below; everything here is net-new.

# Ideas

- s101 precession/nutation for frames: an IAU 2006 (or 2000A simplified) P/N matrix
      plus GMST/ERA beside the existing J2-driven RAAN drift
      (`mps-formula/src/spaceflight/kepler.rs:740-786`); `ephemeris.rs` already
      says sun-synchronous precession is computed wrongly.
- s102 a JPL numerical-ephemeris adapter: DE440/DE441 Chebyshev segment reading and
      evaluation as a reference truth for the Kepler path
      (`ephemeris.rs:309-323` is a 1800-2050 linear extrapolation today).
- s103 tail tables for Mars/Titan/Jupiter atmospheres: a data-only change —
      `PlanetAtmosphere::tail` is `&'static [TailPoint]` and the mechanism is built
      (`mps-formula/src/spaceflight/perturbation.rs:86-113`, `tail: &[]` today).
- s104 tidal torque and Love numbers: spin-orbit coupling and circularisation so a
      body's spin can evolve over cosmic horizons, which `CelestialBody`'s two static
      columns (obliquity, rotation period) cannot express.
- s105 capability negotiation for the GPU contract: `mps_gpu_capabilities_v1`
      (`_v2`, additive) declaring stage support, precision, device count and memory
      headroom, so a fluid-only or fp64-less device answers honestly instead of
      failing inside a stage.
- s106 a host-readable performance surface: structured C/JNI counters (per-phase
      timings, parallel degree, sleeping bodies, event drops, GPU reason codes) as an
      additive `world_step_profile_get`, next to the seven profiler-gated values that
      exist today (`rapier/world.rs:1293-1330`).
- s107 a snapshot replication layer: turn the already-paid-for `frame_generation`
      (POA a705) and per-slot changed bits (POA a731/b801/b802) into a changeset
      encoder (handle + 6 channels + removals) plus an interpolation ring and an
      interest query, so a host stops shipping 144 B per body per frame.
- s108 multi-world group stepping: a `world_group` handle and `world_group_step` with
      a per-world thread pool and a per-world step-time report; worlds are already
      fully independent (own gate, mirror, arena), upstream has per-world pools
      (`rapier/CHANGELOG.md:385-389`).
- s109 a JNI event push trampoline: hold a global reference to a Java listener,
      deliver from the step thread, refuse re-entrancy with the existing
      `HELD_WORLDS` detector; the C side already dispatches
      (`rapier/events.rs:2115,2157`), only the JNI half is poll-only.
- s110 typed Java views of the arena protocol: `gen-java` emits a `*View` class per
      `#[java_struct]` (base address + VarHandle/Unsafe field access + generation
      re-read loop) beside the value classes, so a host drives the command ring and
      reads body slots with no JNI call.
- s111 a deploy-time ABI probe: `abiExportCount` / `abiExportNameAt` /
      `abiMatchesHeader` on the running cdylib, modelled on `mps-ffm`'s
      `abi_recording_roundtrip_probe`, so a JVM can diagnose
      `UnsatisfiedLinkError` without `nm` on a server it cannot reach.
- s112 a standard, self-describing scene interchange format: a versioned JSON scene
      plus schema that asset tools write and the engine compiles to the internal
      binary; the hot-path archive keeps its private versioned binary (clear boundary
      against the archive-v5 item).
- s113 an interaction demo ground on mps-web: interactive Kepler/Hill/slingshot pages
      driven by sliders (mps-formula is dependency-free and wasm-compilable,
      mps-web already depends on it); the site is SSR-only today and zero lines of
      client interactivity exist.
- s114 a web replay viewer: paste or load a `debugRecording` MPSDR blob into
      `debug_replay` and play it back frame by frame; `ReplayViewer.java` already
      reads the format, and the page's own comment says a pasted blob goes through
      the same `parse_blob -> trajectory_svg` path (`debug_replay.rs:276`).
- s115 CCD auto policy: switch `enable_ccd` per step for dynamic bodies whose swept
      motion exceeds a fraction of their own AABB, using the existing per-body
      `rigid_body_enable_ccd` and `max_ccd_substeps`; today CCD is off by default and
      fast bullets tunnel through thin statics.
- s116 frame-boundary auto-migration: reparent a body into the neighbouring
      sector/domain frame when its in-frame coordinate passes edge/2, so frame-local
      coordinates stay small over long galactic runs.
- s117 a Roche-limit breakup event: when a body crosses `roche_limit_for`, spawn
      fragments with velocity impulses (the `body_separation`/`body_blast` pattern),
      off by default.
- s118 pluggable non-spherical gravity: let a host supply its own spherical-harmonic
      coefficients or mascon points, instead of reading a `&'static` coefficient
      table today.

# Plans

- [x] s201 **P0** `isaac_newton::spherical_harmonics_acceleration` is a near verbatim
      copy of `gravitational_models`' that drops the monopole term
      (`scientists/isaac_newton.rs:168` returns `-(ax + cf.x)` where
      `gravitational_models.rs:255` returns `monopole.x - (ax + cf.x)`), and
      `disciplines/mechanics.rs:60` re-exports it, so the wrong magnitude is publicly
      reachable with no test on that path. Replace the copy with `pub use`
      (the file's own pattern at :31/:45/:51) and add a mirror assertion that the
      disciplines re-export and the canonical implementation agree bit-for-bit.
      Merges with the open "26 same-name/different-formula" item at the audit entry.
- [x] s202 **P0** the three JNI macros (`jni!`, `jni_e_c!`, `jni_space!`) each
      duplicate the `catch_unwind` + `set_error(ERR_INTERNAL)` + default-value body
      instead of calling `er::ffi_guard`; five hand-written `extern "system"`
      entries (`rapier/readback/world.rs:27`, `cosmos/readback/world.rs:148`,
      `abi/diagnostics.rs:25`, `abi/readback.rs:36`, `...RustMemoryFree` — the last
      with no barrier at all) bypass the macros entirely and derive a `&mut JNIEnv`
      from an `&JNIEnv` via `&raw const` + `&mut *`. Move the macros onto
      `er::ffi_guard`, give the five entries a barrier, and delete the `&mut`
      construction.
- [x] s203 **P0** extend `verify_ffi_guard` past its four scanned crates: every
      `extern "C"` in the five GPU crates (12 exports unwrapped today — notably
      `mps_gpu_release_v1`, whose drop runs device teardown) plus every
      `extern "system"` in mps-jni; the guard scan currently proves nothing about
      either layer, and a panic crossing into the JVM kills the host.
- [x] s204 **P0** the README scale tables are the one unguarded published surface:
      `README.md:53` / `README-en.md:56` still say 2372/952/856 while
      `mps-web/src/metrics.rs:22` says 2514/978/891. Regenerate the tables from
      `dump-metrics` (marked block) and add a guard that parses both READMEs against
      metrics, including the crate count.
- [x] s205 **P0** `crates/mps-web/src/lib.rs:28-95` carries an inline
      `#[cfg(test)] mod i18n_coverage` byte-for-byte equal to the
      `mps-test/src/web/web_i18n_coverage.rs` mirror, and the
      `no_inline_cfg_test` exemption that permits it no longer has a reason (the
      mirror reads `../mps-web/src` by relative path). Delete the inline module and
      tighten or drop the exemption row.
- [x] s206 **P0** the `unsafe_` (9 tests) and `gpu` (15 tests) mirror folders run in
      no PR job — `_crate.yml`'s `test-features` covers core/cosmos/ffm/web/jni only,
      and ci-jni's `paths` misses `mps-unsafe/**`, `mps-mode-abi/**`,
      `mps-arena/**`. Add them to both so a metadata-table or loader change cannot
      be green on the PR and red at night.
- [x] s207 **P0** the JNI handle guard covers only `WorldHandle`'s magic: cosmos
      worlds, builders and soft bodies are re-cast raw (`cosmos/lifecycle/world.rs:11`
      etc.) and rely on the C-side registry. Add a generic `checked<T>(jlong)` in
      `prelude.rs` reusing the C classifier's alignment + registry check, and route
      the bare casts through it.
- [x] s208 **P0** GPU backend asymmetry: wgpu and CUDA call `probe`/`create` per stage
      (`mps-wgpu/src/soft.rs:41`, `mps-cuda/src/soft_stage.rs:47`) where CANN and
      OpenCL share one `Runtime` (`mps-cann/src/lib.rs:384`), so one handle can hold
      three devices and NVRTC compilation stalls the step; and CUDA maps allocation
      failures to `STATUS_DEVICE_LOST` (`mps-cuda/src/driver.rs:492`), permanently
      latching the device on one OOM. Share the Runtime (matching CANN/OpenCL) and
      classify allocation failure as budget/init, not lost.
- [x] s209 **P0** the English-comment ratchet's scan is 13 `.rs` paths while its own
      doc claims the tree is clean: `crates/mps-cosmos/cbindgen.toml:10-39`
      (18 lines), `crates/mps-cosmos/Cargo.toml:19-20` (2 lines) and ~296 lines in
      `crates/mps-test/java/**` are outside it. Extend the scan to every source type
      under `crates/` with per-file baselines (a falling baseline for the Java
      fixtures), and translate the 20 TOML lines now.
- [x] s210 **P0** add an `abi-audit` xtask step that cross-checks the three
      declaration surfaces that drift apart silently today: the declarations in
      `crates/*/include/*.h`, every `#[no_mangle]`/`export_name` in the workspace,
      and the macro-derived Java list; `jni_signature_consistency.rs` compares only
      fixtures ⊆ canonical, so hand-written entries (`abiLastErrorMessage`,
      `RustMemoryFree`) have no reviewer at all.
- [x] s211 **P1** English-ify the frame names that are Chinese string literals and
      reach archives and recording streams: `mps-cosmos/src/galaxy.rs:101,142,153`,
      `mps-cosmos/src/solar_system.rs:112,124,139`; hoist them to constants.
- [x] s212 **P1** give `orbit_diagnostics` and `roche_limit_for` their promised FFI
      exits — the module documents itself as "purely observability exports" and has
      none, while `hill_radius_for` (ffi.rs:1602) has one; additive `cosmos_*`
      wrappers plus the JNI mirror.
- [x] s213 **P1** make `galaxy.rs:108` match the module's own skip rule
      (`offset_within_sector` failing currently falls back to `(0,0,0)` and parks a
      star on the sector origin), and give the root-walk loops
      (`frames/graph/query.rs:46`, `transform.rs:27`) a depth guard so a restored
      cyclic frame fails instead of hanging.
- [x] s214 **P1** i18n guards, three holes: variable keys (`t!(title_key)` in
      `pages/quickstart.rs:34`, `t!(key)` in the sidebar) are invisible to the
      literal-only scan; no check binds call-site named parameters to `.ftl`
      placeholders; and `unused_fluent_keys` counts every string literal as used.
      Close all three with a fixture in `web_audit_guards.rs`, same report shape.
- [x] s215 **P1** the deployment chain still assumes a router: `pages.yml:111-131`
      hand-maintains 15 page paths (plus `/404`) and `ci-web.yml:74` asserts
      `GET /404 → 200` against an SSR single page. Export the one document, emit an
      anchor-based sitemap, and assert on content markers instead of status codes.
- [x] s216 **P1** clear the ~45 dangling references to `BOUNDARY.md` and
      `OPTIMIZATION.md` (both deleted with `docs/`): move the still-valid rules into
      POA or AGENTS.md, rewrite the references — including the two `.ftl` user-facing
      strings and the `dump-metrics` header template — and extend
      `docs_index_consistency` to check named documents exist.
- [x] s217 **P1** `world_step` has no fixed-step accumulator, no catch-up substeps
      and no interpolation, while `mps-cosmos` substeps the same host frame and
      rejects `dt > 1 s` differently (`world.rs:32` vs `world.rs:597`): add the
      accumulator plus a dropped-frame counter, publish a previous-tick pose through
      the existing seqlock mirror for render interpolation. No ABI change.
- [x] s218 **P1** the unconditional per-step O(n) passes (`world.rs:1193` full-body
      update after the incremental sync, `world.rs:1141` user-force clearing,
      `world.rs:43` per-step region `Vec`/`HashSet` allocation) and the per-step
      `arena_idx_map` rebuild (`world.rs:778`): gate them on the increment being
      non-empty and reuse scratch buffers owned by `PhysicsWorld`.
- [x] s219 **P1** open contact modification safely: `events.rs:1737` refuses every
      pair-filter/`modify_solver_contacts` registration with `ERR_UNSUPPORTED` (so
      one-way platforms are impossible without a fork), while rapier's
      `PhysicsHooks` exists. Open a POD-contract slot with the existing
      re-entrancy detector as the enforcement, as the rapier C bindings do.
- [x] s220 **P2** maths fixes with measured value instead of absolute thresholds:
      `math.rs:102/1040/224` normalise/invert with `f64::EPSILON`, which zeroes
      legal small vectors in the 2^80 m domain; `kepler.rs:302/304/786`,
      `debris.rs:281`, `superfluidity.rs:886` sit outside `clamp_unit`'s claimed
      coverage; `tyndall.rs:27` denies the existence of `bessel.rs` (462 lines) that
      it itself calls; `galactic_dynamics.rs:11` hardcodes `G_UNITS` and
      `albert_einstein.rs:31` a second `PARSEC`. Fix the thresholds, add the clamps,
      correct the docs — and let a scan assert "no X" docs against `X.rs`.
- [x] s221 **P2** unwrap-to-error cleanup: `sensor.rs:238,252`,
      `soft_body.rs:4389`, `hair.rs:242`, `volcano.rs:635`,
      `cross_validate.rs:501,517` turn a deleted handle or a poisoned mutex into an
      unrecoverable `ERR_INTERNAL`. Map them to `ERR_NOT_FOUND` and poison-tolerant
      reads. Overlaps the existing function-level handle-lookup audit; this is its
      first batch.
- [x] s222 **P2** n-body paths: `astro_nbody_direct_accelerations_bare`
      (`astrophysics.rs:359`) validates nothing and documents that callers must
      guarantee non-overlap (softening = 0 gives inf); the plain direct path is a
      serial O(n²) up to 100k particles where the same file ships Barnes-Hut and
      FMM. Add the minimum validation and parallelise the direct loop.

# Scan-plan execution record (2026-12-10, rounds 1-3)

All 22 scan items (s201–s222) are implemented and checked above. Three rounds,
each at most 8 parallel sub-agents; every round was verified with the project's
own gates. Round 1 covered s201–s210 (the P0 set, minus the two deferred
items), round 2 s211–s215/s217/s218 plus the deferred s207/s210, round 3 the
re-run of s214/s216 and s219–s222.

Verification after the final round: `cargo test -p mps-test` suites green under
every feature combination (formula 654, core 1904, cosmos 1202, jni+unsafe_+gpu
2505, web+guards 697); `cargo fmt --check` clean on every touched crate; clippy
clean on every touched crate; `xtask abi-audit` 1284/1284 declarations matched;
`xtask web-audit` nine checks green; metrics and both README scale tables
regenerated (TEST_COUNT 2572, JNI 905, CORE_FFI 1127).

Behaviour changes a host must know about (all additive at the ABI level):

- the two `world_set_*pair_filter*_callback` entries now really register a POD
  filter instead of refusing (s219), and two additive contact-modification
  entries were added; `COSMOS_ABI_VERSION` went 5 to 6 for the five additive
  orbit-diagnostics exits (s212), which is that header's own convention;
- `astro_nbody_direct_accelerations_bare` now refuses non-finite `G`, invalid
  particles, coincident or subnormal pairs and overflowing pairs instead of
  answering inf/NaN (s222);
- `spherical_harmonics_acceleration` (and its checked twin) treat
  `1 m < r < equatorial_radius` as inside the body (zero vector / `OutOfDomain`)
  rather than as outside (s220);
- `Matrix3f64::try_inverse` returned the transpose before this round; it is now
  the mathematically correct inverse. Its only caller,
  `continuum_deformation_gradient`, has no test or caller in the tree, so the
  fix changes no observable behaviour; it makes the FFI correct.

Follow-ups found while implementing, not yet scheduled (candidates for the next
ideas round):

- s220 left two sibling `radius < 1.0` guards (quadrupole at
  `gravitational_models.rs:450`, zonal at `:520`, the latter already has the
  `equatorial_radius` parameter), one `(1.0 + x).ln()` in `astrophysics.rs`
  `nfw_enclosed_mass`, and one inline `.clamp(-1.0, 1.0)` in
  `material_mechanics.rs:172` — all the same class the item cleaned;
- code-side references to the retired `docs/**` documents (evidence files,
  `PHYSICS_EXPANSION_PLAN.md`, `CLAUDE.md`, `devlog/CHANGE_LOG.md`,
  `docs/CHECKPOINT_RECOVERY.md`, `docs/adr/0042-0044`): s216 cleaned the
  BOUNDARY/OPTIMIZATION pair; the `docs_index_consistency` guard now checks the
  documents markdown names, and its module doc records the code-side sweep as a
  separate round;
- two `cross_validate` mirror tests assert a divergence of zero after one step,
  but mass properties only refresh after the first step, so the assertion is
  vacuous (s221 author): they need a second step or a mass-property refresh
  before the divergence is read;
- pre-existing and untouched this round because they are outside the scan plan:
  clippy `type_complexity` at `mps-core/src/rapier/minecraft.rs:550/573`, a
  `manual_unwrap_or` at `mps-jni/src/rapier/state/spaceflight.rs:43`, a rustfmt
  1.11 drift at `mps-core/src/rapier/anvilkit.rs:477` (it fails `xtask verify`'s
  fmt step locally), and the `ring` 0.17.14 MSVC build-script failure that blocks
  a full `-p mps-web` build on this machine (a `CARGO_TARGET_DIR` on another
  drive verifies it compiles).

## 2026-12-14 same-frame separation overflow

- [x] Reject unrepresentable same-frame differences while retaining large finite displacements and cross-frame precision checks.

## 2026-12-14 frame position query overflow

- [x] Check direct position queries for overflow during rotation and translation. Preserve separation and precision error behavior.

## 2026-12-14 frame reparenting overflow

- [x] Verify that reparenting rejects overflow from finite inputs and preserves the original frame, position and velocity on failure.

## 2026-12-14 ingress resize test shutdown

- [x] Stop retrying a full queue when the resize test requests writer shutdown. Cover the interleaving without relying on a timeout.

## 2026-12-14 queued force and torque wake-up behavior

- [x] Compare sleeping bodies after direct and queued force and torque calls with both wake-up settings. Preserve the caller's choice through the queue.

## 2026-12-14 frame conversion at large origins

- [x] Preserve local offsets across pure translations while retaining the existing sector, rotation and separation contracts.

## 2026-12-14 translated eclipse geometry

- [x] Preserve eclipse attenuation under a common translation in the RapierForce solar radiation and solar wind paths.
- [ ] Apply center-relative eclipse geometry to the explicit integrator path; this round only changes RapierForce.

## 2026-12-14 JNI celestial root position output

- [x] Return an output-copy error after a successful celestial root lookup, without overwriting a lower-level lookup error.

## 2026-12-14 magnetic torque lifetime

- [x] Check constant angular velocity increments across steps and preserve only user torque after unregistering the magnetic law.

## 2026-12-14 kinematic target composition

- [x] Exercise both setter orders in the rigid-body mirror, preserve pending rotation when setting translation, and verify the resulting motion.

## 2026-12-13 physics and delivery review

- [ ] Reproduce and correct frame conversions, gravity, moving sources and atmospheric drag.
- [ ] Cover collision filters, time accumulation, events, joints, force reports, ray batches and XPBD with mirror tests.
- [ ] Verify unload and restore state, JVM quickstart, native packages and device reporting.
- [ ] Regenerate metrics, run workspace tests and inspect the release-facing changes.
