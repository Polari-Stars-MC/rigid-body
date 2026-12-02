# Ideas

- Keep unsupported cases explicit instead of returning plausible placeholder values.
- Define compatibility policies before changing published ABIs, generated headers, or archive formats.
- Keep tests in the `mps-test` mirror; do not add `#[cfg(test)]` to production crates.

# Plans

## Completed

- Completed the first two high-priority repair batches across Formula, Core FFI/arena, Cosmos, JNI, FFM, xtask, and Web: spherical monopole gravity, three-dimensional Barnes-Hut, rotating-frame inertial forces, shared-arena lifetime/event/handle safety, bridge alignment and overflow checks, articulation rollback, shell boundaries, Van der Waals/Maxwell/Kepler domain checks, radio ID contracts, JNI array lengths and empty slices, API documentation examples, and duplicate relativistic formulas.
- Added the JNI signature guard for 138 native declarations across six Java fixtures, the Web i18n guard, and P3-3/P3-4/P3-5 regression coverage. Test metrics now report 1928 tests.
- Cosmos now rejects `dt > 10s` consistently, uses the corrected attitude integrator, validates frame velocities, skips unavailable cross-root sources, preserves v4 archive compatibility, unloads only after a successful archive write, and explicitly restores missing cold-archive angular velocity as zero.
- The affected crates and `mps-test` compile successfully; targeted tests and `git diff --check` pass. Generated headers and repository-root `rapier/` vendor changes are excluded from source repairs.

## Open Issues

### High priority

- [ ] Resolve the vendored Rapier/Parry formatter and compiler baseline so the full `cargo fmt --check` and workspace acceptance gate can run cleanly.
- [ ] Design archive v5 to persist angular velocity while retaining v4 reading and migration support.
- [ ] Complete a capacity-safe design for the legacy bridge slot ABI; its current ABI has no capacity parameter, so native code cannot prove the caller allocation size.
- [ ] Decide the feature-gated ABI contract: default stubs, feature-specific headers, or an explicit union-header contract.
- [ ] Decide and implement Cosmos body removal, body angular velocity/torque, and flight C ABI; keep collision in design review.

### Numerical and physics

- [ ] Re-derive and benchmark J3/J4, 1PN/2PN, and full Lambert convergence including retrograde transfers; current code has domain and finite-result guards only.
- [ ] Unify and verify Cosmos and Formula perturbation, orbital diagnostics, frame reparenting, cross-root, and archive boundary behavior.
- [ ] Define the concrete equation-of-state contract for the Maxwell relation; it currently returns `None` when no EOS is supplied.

### JNI, tooling, and Web

- [ ] Extend JNI signature checks to dynamic-library symbols and feature-specific exports; the current guard checks source DSL against six Java fixtures.
- [ ] Validate every Web API example against generated headers, rendered anchors, duplicate IDs, and derived metrics.
- [ ] Make `gen-java` fail on unknown types, enum parsing, nested layouts, and unsupported arrays, or generate those types correctly; compile generated Java in CI.
- [ ] Finish remaining Web content checks, language-cookie validation, and sidebar reachability checks.

### Engineering quality

- [ ] Port the `wip/soft-data-move` sleep guard onto the current implementation; do not merge the stale branch.
- [ ] Delete or archive stale branches: `pr-2`, `pr-3`, `pr-4`, and `merge/space-motor-extensions`.
- [ ] Create the numeric-domain migration inventory and ABI compatibility plan.
- [ ] Add Miri, ASAN/nightly, and `cargo audit` CI checks.
- [ ] Decide the legacy comment-language policy, then add a non-blocking counter; do not mix bulk translation with behavior changes.
- [ ] Complete function-level audits for the remaining core files that only received static scanning, prioritizing `from_raw_parts`, `Box::from_raw`, capacity multiplication, handle lookup, and feature gates.

## Next steps

1. Resolve the vendor baseline and restore the full acceptance gate.
2. Finalize archive v5 and compatibility tests.
3. Harden the generator, dynamic ABI/JNI export checks, and Web example validation.
4. Complete J3/PN/Lambert numerical work using reference data.
5. Finish stale-branch cleanup, numeric-domain migration, CI safety checks, and the legacy comment policy.
