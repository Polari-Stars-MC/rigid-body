# Ideas

- `x001` — Point the `docs_index_consistency` guards at `devlog/` permanently, so a future
  cleanup of the documentation tree cannot leave a guard pinning a deleted directory.
- `x002` — The per-module C ABI index was removed on 2026-12-01 at the owner's request; do not
  reinstate `CAPABILITY_MAP.md` or an `xtask capability-map` subcommand. If the "which entries
  have no JNI binding" question comes back, answer it from `rigid_body.h` plus `mps-jni/src/lib.rs`
  greps, or add a guard test — not a generated markdown page.
- `x003` — Retire the remaining dangling `docs/…` references in source comments, either by
  pointing them at the site page that covers the same topic or by dropping the citation. A
  comment that cites a deleted file is worse than no citation. `crates/mps-core/src/rapier/
  fluid_sph.rs` and `granular.rs` additionally cite `.hermes/plans/…`, which is not in the
  repository at all.
- `x004` — Retire `wip/soft-data-move`: re-apply its 12-line sleep guard on top of the current
  `soft_upstream.rs` instead of merging a 148-commit-stale branch.
- `x005` — Prefer "make the unsupported case loud" over "leave the approximation silently in
  place": every placeholder found in P3-1/P3-2/P3-5 currently returns a plausible number, which
  is the one failure mode no test can notice.
- `x006` — Do not add capability to `soft_cloth_*` / `soft_balloon_*` / `soft_rope_*`. They are
  composition constructors by design and inherit the whole `soft_body_*` surface (P3-4).
- `x007` — If the Java host ever needs "force at a point" through the command buffer, that is a
  protocol version bump, not a patch; keep it out of the P0/P3 work queue until the host is ready.

# Plans

## Done

- [x] Restore a green acceptance gate after the 2026-12-01 structural overhaul
      -> 26:12:01 21:21:33
- [x] Port the web audit from `crates/mps-web/scripts/web_audit.py` to
      `crates/xtask/src/web_audit.rs` so `verify` needs no Python interpreter
      -> 26:12:01 21:21:33
- [x] Remove the capability map entirely: `devlog/CAPABILITY_MAP.md`,
      `crates/xtask/src/capability_map.rs`, the `xtask capability-map` subcommand, the `verify`
      step and the CI step -> 26:12:01 21:32:10
- [x] P3-2 A — the command ring rejects `AddForceAtPoint` (12) with `ERR_UNSUPPORTED` instead of
      silently applying it at the centre of mass -> 26:12:01 23:08:18
- [x] P3-6 guard — link-time proof that every symbol in `rigid_body.h` / `cosmos.h` exists in the
      default build, with the 31 feature-gated names allowlisted (`crates/mps-test/build.rs`,
      `crates/mps-test/src/abi_symbols.rs`) -> 26:12:01 23:08:18

## P3 overview

P3 here means "already 90% finished, and the last 10% is the part that decides whether the
feature is honest". Every item below lists how to *prove it is still open* — the same discipline
`docs/ROADMAP.md` §5 used before it was retired. Counts are snapshots from 26:12:01; if a number
matters, derive it in a guard instead of quoting it in prose.

| id | workstream | size | touches published ABI | silent-failure risk |
| --- | --- | --- | --- | --- |
| P3-1 | formula placeholders (`maxwell_relation_1` ×2) | S | no | high (returns `0.0`) |
| P3-2 | command 12 `AddForceAtPoint` ignores the point | M | no (behaviour) | high (wrong physics) |
| P3-3 | `*_at_local_point` torque variant | S | no | low (cosmetic) |
| P3-4 | `cloth`/`balloon`/`rope` "only one export" | S | no | none (by design) |
| P3-5 | `fluid_sph` / `granular` "Phase 1" boundary lost | M | no | medium |
| P3-6 | `anvilkit_*` declared but not built | M | no | high (link error) |
| P3-7 | Java reachability: no binding / no fixture | L | no | medium |
| P3-8 | `mps-cosmos` gaps (remove body, body spin, collision) | L | yes (new entries) | medium |
| P3-9 | test-mirror density | M | no | medium |
| P3-10 | comment language (11618 Chinese lines) | S | no | none |
| P3-11 | structural duplication (same physics 2–3 times) | L | no | high (drift) |

## P3-1 formula placeholders return a plausible zero

**State.** `maxwell_relation_1` exists twice, both stubs returning `0.0`:
`crates/mps-formula/src/thermodynamics.rs:759` and
`crates/mps-formula/src/scientists/ludwig_boltzmann.rs:222`. Each carries a `stub` comment; the
second is a copy that will not receive the first one's fix.

**Why it matters.** A `0.0` is indistinguishable from a correct `0.0`, so neither the mirror
tests nor a reviewer can notice the gap. This is the whole P3 category in one line.

Steps:
- [ ] Decide the contract: an ideal-gas closed form plus an explicit "not supported for other
      EOS" error, **or** removal. Do not keep a silent `0.0` under either choice.
- [ ] Keep one definition. The `scientists/` copy becomes a re-export so a later fix cannot land
      in one place only.
- [ ] Add a cross-check against the other Maxwell relation: for a van der Waals gas the two
      finite-difference sides must agree to ~1e-8, which fails loudly on a stub.

Acceptance: `cargo test -p mps-test --lib maxwell` — the van der Waals cross-check must fail
against today's code and pass only after the fix.
Risk: if either copy is reachable from a C ABI wrapper, change the `_checked` variant, never the
published one.

## P3-2 command 12 applies force at the centre of mass

**State.** `crates/mps-core/src/rapier/world.rs` — the drain loop applied command `12`
(`AddForceAtPoint`) as `body.add_force(...)`, i.e. at the centre of mass. The 32-byte `CommandSlot`
is `cmd_type` + `body_index` + three doubles, so there is **no point to carry**: the slot cannot
express the operation it is named after.

**Why it matters.** The host believes it is pushing a wing surface; the engine pushes the centre
of mass. No error, no log, wrong torque. This was the most expensive item in P3.

**Done (A).** The drain loop now rejects command 12 with `ERR_UNSUPPORTED` before the body lookup,
so the host sees the failure instead of silently wrong physics. No ABI change, no protocol change.

- [x] **A.** Reject command 12 in the drain loop -> 26:12:01 23:08:18
- [x] Mirror test `world_step_rejects_add_force_at_point_command`: asserts the command is consumed,
      `last_error_code() == ERR_UNSUPPORTED`, the message names `AddForceAtPoint`, and the body
      velocity is still zero (a silent COM force would have moved it) -> 26:12:01 23:08:18
- [x] Document the contract on `CommandType::AddForceAtPoint` and in the drain loop, so the next
      reader does not "fix" it back to `add_force` -> 26:12:01 23:08:18
- [ ] **B (only if a host needs it).** Protocol v3: `CommandSlot` 32 → 56 bytes, arena
      magic/version bump, both headers' docs regenerated, Java writer updated in the same commit.
- [ ] Ask the owner whether any out-of-repo Java caller used command 12 (in-repo fixtures have no
      command writer, so the blast radius is external only).

Risk realised: a host that relied on the accidental COM behaviour now gets `ERR_UNSUPPORTED`. That
is the intended trade — a visible error over a wrong torque — and it is recorded in the log.

## P3-3 `rigid_body_add_torque_at_local_point` takes a point it does not use

**State.** `crates/mps-core/src/rapier/rigid_body.rs:1171` names the parameter `_local_point`
because a pure torque is point-independent — the force-at-point sibling at line 1155 *does*
transform the point and is correct.

**Decision.** Not a physics gap and **not** something to "implement". Either the name is a
mistake or it is deliberate API symmetry with the force variant.

Steps:
- [ ] Keep the ABI name (published), document in the header comment that the point is validated
      but has no effect because torque is a free vector.
- [ ] Pin the behaviour with a test, so a future contributor does not add a spurious
      `r × τ` term to satisfy the unused argument.

Acceptance: a test named `torque_at_local_point_ignores_the_point_by_design` that asserts two
calls with different points produce identical angular velocity.

## P3-4 `cloth` / `balloon` / `rope` are not skeletons

**Correction to an earlier reading of this repo.** Each module exports exactly one function
(`soft_cloth_create`, `soft_balloon_create`, `soft_rope_create`) and that is the design, not an
unfinished feature: the constructor composes a regular `SoftBody` into the world's `SoftBodySet`,
so `soft_body_apply_wind`, `soft_body_set_tear_strain`, `soft_body_read_particles`, sleep and
energy already work on the result. The `cloth.rs` header says so explicitly.

Steps:
- [ ] Do **not** add a `soft_cloth_step` / `soft_cloth_destroy` family. That surface exists once,
      as `soft_body_*`, and a second copy would drift.
- [ ] Prove the inheritance claim for all three with at least one test each: read back particles,
      apply wind, tear, and sleep/wake. Today only `cloth` documents the claim; `balloon` and
      `rope` need the same paragraph or the same test.
- [ ] If a test shows a capability genuinely does **not** work on the composed body (for example
      a tear path that needs triangles), fix the module header rather than widening the ABI.

Acceptance: three mirror tests, each named `<module>_inherits_soft_body_surface`.

## P3-5 `fluid_sph` / `granular`: the "Phase 1" boundary is gone

**State.** Both module headers say "Phase 1 of the roadmap" and cite `.hermes/plans/…` — a path
that is not in the repository, so "Phase 1" now means nothing to a reader and nothing to CI.
The code is a thin marshalling layer over the vendored fork's `FluidWorld` / `GranularWorld`.

Steps:
- [ ] Write the boundary down inside the repo: what is supported, what is deliberately refused,
      what Phase 2 would be. The module header is the right place; `devlog/POA.md` holds the plan.
- [ ] Replace every silent approximation with `ERR_UNSUPPORTED` (for example an SPH option that is
      parsed but not forwarded). Grep for parameters accepted and never read.
- [ ] Drop the `.hermes/plans` citation (see `x003`).

Acceptance: `grep -r "\.hermes" crates/` returns nothing, and each "not supported" branch has a
test that asserts the error code.

## P3-6 header promises symbols the default build does not contain

**State, measured.** Parsing both headers and diffing against the default `cdylib` gives
**31 declared-but-absent symbols**, not 19: 22 under `anvilkit-bridge` (the 19 `anvilkit_*`
entry points plus three `material_*` helpers that live in that module) and 9 under
`relative-force` (the `rigid_body_*_at_local_point` pair with their `*_flag` variants, plus the
five `world_*relative_force*` accessors). Cause: cbindgen parses source *text*, so it emits
`#[cfg(feature = ...)]` items regardless of the feature set being built — the header is the union
over features while any single build is a subset.

**Done: the guard.** `crates/mps-test/build.rs` parses both headers, turns every declared name
into an `extern "C"` reference and generates `$OUT_DIR/abi_symbols.rs`; the test binary links only
if every declared symbol exists in the default build, so drift fails with the symbol's own name in
the link error — the information `nm` would give, without needing `dumpbin`/`nm`/`llvm-nm` (none
of which exists on this dev box, and each CI OS has a different one). Verified negatively:
dropping one allowlist entry produces `LNK2019: unresolved external symbol anvilkit_app_create`.

- [x] Symbol guard plus a `GATED` allowlist of the 31 names -> 26:12:01 23:08:18
- [x] Second test asserting no allowlist entry goes stale (each name must still appear in a
      header) -> 26:12:01 23:08:18

Still open — the header's promise itself. Options (owner decision):
- [ ] **A.** Ship default-build stubs returning `ERR_UNSUPPORTED` for the 31 names, so the header
      is true for every build. Largest change; keeps every ABI name identical.
- [ ] **B.** Generate the header per feature set and let hosts include the bridge declarations only
      when they opt in.
- [ ] **C.** Declare the union contract explicitly in both headers: a symbol behind a feature is
      present only in builds with that feature. Zero code change, and the guard already names the
      31.

## P3-7 Java reachability and fixtures

**State (snapshot).** 1015 C ABI entry points; 625 are referenced from a `jni!` body, so roughly
390 have no Java path at all. On the other side there are ~750 `jni!` exports and the Java
fixtures declare far fewer `native` methods, so the JNI layer is wider than the fixture set that
exercises it. Some `jni!` naming is not a mechanical camelCase of the Rust name, so a naive
mapping guard would produce false positives.

Steps:
- [ ] Build the guard **before** the coverage work: parse `jni!` bodies for the C symbol they call
      and the Java method name they export, then parse `crates/mps-test/java/**/*.java` for
      `native` declarations. Emit the difference as a sorted list.
- [ ] Land the guard with a per-module allowlist (each entry one line + reason), so the number can
      only go down. Same pattern as `verify_ffi_guard::ALLOWLIST`.
- [ ] For the non-mechanical names, record an explicit mapping table next to the `jni!` call —
      the guard should fail on an unmapped name rather than guess.
- [ ] Then close gaps by host priority (rigid body / world / collider first; disaster and
      rendering-only modules may stay unbound with a reason).

Acceptance: `cargo test -p mps-test --lib jni_` — unbound symbols and unexercised natives are
both enumerated, and the allowlist is non-growing.

## P3-8 `mps-cosmos` capability gaps

**State.** Verified against `crates/mps-cosmos/include/cosmos.h` and `src/ffi.rs`:
- no body removal: the only `remove` entry is `cosmos_world_radio_remove_reflector`, while
  `mps-core` has several (`world_remove_collider`, `hair_system_remove`, `disaster_remove`, …);
- no per-body angular velocity: `cosmos_frame_set_angular_velocity` /
  `cosmos_frame_angular_velocity_out` exist only for frames;
- no collision detection: bodies carry a radius the header says is used for inertia, and
  `flight/*` (trim, stability, dynamics) has no exported entry at all.

Steps (in the order below; each is independent):
- [ ] `cosmos_world_remove_body` — pure addition, mirrors the core pattern, needs a slot-free /
      handle-stability decision and a mirror test. Cheapest real win.
- [ ] Per-body angular velocity + torque entry points, so attitude dynamics can be driven from
      Java. Medium; must respect the "in-frame coordinates are authoritative" rule.
- [ ] Decide `flight/*`: export `trim` / `stability` (they are pure math on a state vector and
      useful to hosts) **or** delete them. Leaving 40 kB with no export is the worst option.
- [ ] Collision: do **not** start it here. It contradicts the "cosmos must not depend on
      mps-core, no shared arena" rule in spirit and needs a design note first; record the decision
      explicitly as out of scope rather than leaving it implied.

Acceptance: `cosmos.h` declarations still equal implementations one-to-one (existing guard), plus
one mirror test per new entry; a POA line recording the collision decision.

## P3-9 test-mirror density

**State (snapshot).** 78 module basenames under `crates/mps-core/src/rapier/`; 128 files under
`crates/mps-test/src/rapier/`; 14 core modules have no same-named mirror file. On the formula
side, 69 files under `crates/mps-formula/src/scientists/` are covered by a single 129-line
aggregation test, so most of those formulas have never been evaluated by anything.

Steps:
- [ ] Rank the 14 by "is it reachable from a C ABI entry that a host can call" and cover those
      first; a module with no export and no caller gets an allowlist entry instead.
- [ ] For `scientists/`, test the formulas that core or cosmos actually call, and allowlist the
      rest as data-only. Do not manufacture 69 test files to make a ratio look good.
- [ ] Extend `verify_module_mirror` so every allowlist entry requires a reason comment — the same
      shape as the `ffi_guard` allowlist.

Acceptance: the guard prints the covered ratio and fails on an allowlist entry without a reason.

## P3-10 comment language

**State.** 11618 comment lines contain Chinese characters; `AGENTS.md` requires English-only
comments and can only be edited by a human.

Steps:
- [ ] Ask the owner to pick: (a) "English for new and changed comments, legacy left alone" and
      relax the rule, or (b) a staged translation with a per-crate order.
- [ ] Whichever wins, add a non-blocking counter so the number cannot silently grow: a test that
      prints the ratio, or a CI warning step.
- [ ] Never mix a translation into a behaviour-changing commit; it makes both unreviewable.

Acceptance: the decision is recorded here and the counter exists. No bulk rewrite without it.

## P3-11 structural duplication

**State (snapshot, all verified by name search).** `relativistic_total_energy` is defined three
times; `mps-formula/src/spaceflight/` has 9 files while `mps-cosmos` carries its own 4; the
soft-body stack has four implementations (`soft_body.rs` 5435 lines, `soft_data.rs` 1881,
`soft_upstream.rs` 548 in core, plus `mps-formula/src/softbody.rs` 798).

**Why it matters.** Duplication is survivable until one copy is fixed. `maxwell_relation_1`
(P3-1) is already an instance, and the `wip/soft-data-move` branch (`x004`) exists precisely
because two soft-body writers disagree.

Steps:
- [ ] Name the authoritative implementation per concept (formula = math, core = rapier state,
      cosmos = its own state) and write that mapping into the crate that owns each concept.
- [ ] Turn copies into re-exports where the dependency direction allows it
      (`mps-formula` may not depend on `rapier`; `mps-cosmos` may not depend on `mps-core`).
- [ ] Add a guard: a name search asserting one definition per listed symbol, with an allowlist for
      deliberate mirrors, so a fourth copy cannot be added silently.

Acceptance: `relativistic_total_energy` resolves to one definition; the guard test lists the
remaining deliberate mirrors with reasons.

## First repair batch: physics and shared-memory safety

- [x] Restore the monopole term in the spherical-harmonic acceleration path and add a regression check.
- [x] Replace the Barnes–Hut quadtree with an octree that retains the z dimension and aggregates coincident particles.
- [x] Add rotational inertial acceleration to the Yoshida4 and ForestRuth8 framed-body path.
- [x] Reject unsupported fork execution explicitly because the backend is not integrated into world_step.
- [x] Serialize shared-arena lifecycle changes with the world write lock.
- [x] Make command-ring overflow observable through the existing error slot without changing the ABI.
- [x] Reject non-finite force-queue payloads before they enter Rapier.

Acceptance: targeted formula/core/cosmos tests pass where the local build has enough disk space; no published C ABI name or parameter changes; all unsupported paths report an explicit error.

## Suggested order

1. **P3-2 A** — the only item producing confidently wrong physics today.
2. **P3-6** — link-time failure for any C host that reads the header; the `nm` guard it adds
   covers the whole surface.
3. **P3-1** — silent zero, cheap to fix, already duplicated.
4. **P3-4 + P3-5** — evidence and boundaries; turns "looks unfinished" into "is finished".
5. **P3-8 remove-body** and **P3-9** — real gaps with contained blast radius.
6. **P3-7** — the guard first, coverage after; the allowlist makes progress measurable.
7. **P3-10 + P3-11** — long-running, need an owner decision before any code moves.

## Explicitly out of scope

- Collision in `mps-cosmos` (see P3-8) — needs a design note, not a patch.
- Command-protocol v3 for point forces (P3-2 B) — blocked on a host that needs it.
- Numeric-domain migration and `_checked` variants — tracked separately below.
- Restoring `docs/` or the capability map — both retired deliberately.

## Open items carried from earlier reviews

- [ ] Re-apply the `wip/soft-data-move` sleep guard (`e5c949b`) to `soft_upstream.rs`
- [ ] Delete the stale branches `pr-2` / `pr-3` / `pr-4` and `merge/space-motor-extensions`
- [ ] Numeric-domain migration: 167 `extern "C"` entries in `mps-formula`, 24 `_checked` variants
- [ ] Give `cosmos.h` its own macro prefix (`ARENA_MAGIC`, `BODY_SLOT_STRIDE`, `CMD_SLOT_STRIDE`
      still share names with different values in `rigid_body.h`)
- [ ] Add Miri / ASAN / `cargo audit` to CI; about 800 `unsafe` blocks in `mps-core` are
      currently unverified by any mechanised check
