#Ideas

- [ ] I01 Evaluate whether cross-frame gravity should retain sector-lattice deltas and translation residuals until the final `Offset` is formed. The query path already has an integer fast path; the force path currently localizes a source to one `f64` coordinate first.
- [ ] I02 Decide whether domain unload should remain an in-memory freeze/cache operation or gain true eviction that removes runtime frames and bodies after a durable archive.
- [ ] I03 Evaluate a time-evolving ephemeris interface for solar and multi-star systems; current builders primarily create epoch states from Kepler elements.
- [ ] I04 Add source-backed atmosphere tail tables and height-dependent solar-activity response when suitable public data and provenance are available.
- [ ] I05 Consider deterministic, query-keyed belt sampling and a spatial index if belt populations need repeatable network/replay behavior or frequent local queries.
- [ ] I06 Consider frame-aware radio propagation if radio is expected to operate across the same scales as FrameScope.
- [ ] I07 Evaluate host-supplied harmonic coefficients or mass-point distributions after the source lifetime and ABI contract are defined.

# Plans

## Objective

Make `mps-cosmos` numerically trustworthy across its supported frame scales, keep physics and persistence paths consistent, and state unsupported cases explicitly. Preserve the crate boundary: `mps-cosmos` must not depend on `mps-core`; shared protocol machinery belongs in `mps-arena`, and pure equations belong in `mps-formula`.

## Standing constraints

- Coordinates in a frame are authoritative. Rapier `translation` is a projected cache; force laws consume relative `Offset` values.
- Keep the eight-level frame hierarchy and existing published C ABI stable. Add ABI surface only; any incompatible contract needs a separately versioned design.
- Keep production tests in the matching `mps-test` mirror. Do not add `#[cfg(test)]` to source crates.
- Every `extern "C"` entry remains behind `ffi_guard`; panics must unwind to that boundary.
- Generate headers and metrics from their sources; never edit generated artifacts by hand.
- Reject unsupported or unrepresentable states explicitly. Do not substitute plausible coordinates or values after a failed conversion.

## Active route

### P0 — Close force-coordinate correctness gaps

- [x] P0.1 **Preserve precision through force construction.** The frame-aware gravity path keeps endpoint frame tags, validates resolvability, and uses the sector-lattice separation before rounding. Mirror coverage checks both directions at `±1.25 m`, celestial and n-body terms, same-frame behavior, rotated probe basis, and the `CosmosWorld::step` wiring.
- [x] P0.2 **Make failed frame conversion fail closed.** Different-root and unresolvable frame sources are skipped instead of mixing coordinate systems; frame-local and root-path integration writebacks reject non-finite position or velocity candidates before mutating authoritative state. The cross-root mirror now pins the skip policy.
- [x] P0.3 **Test translation invariance and both integration routes.** Cosmos mirror coverage exercises frame-aware force construction in both integration modes, RapierForce central-body-relative drag, and explicit-integrator center-relative eclipse geometry for solar radiation and solar wind. The explicit path also checks disabled eclipse and unresolved/missing center cases.
- [x] P0.4 **Reconcile the test metric.** `dump-metrics` regenerated the canonical count after the new mirror tests; the prior one-test discrepancy is resolved by the source-derived count.

**P0 exit:** the force path uses frame-compatible relative quantities, invalid conversions cannot produce a plausible force or mutate world state, both integrators pass the shared boundary cases, and the test count has a documented source of truth. Completed 2026-12-14; Cosmos suite: 510 passed, 8 ignored. JNI mode validation was also aligned and covered by one targeted mirror test. Generated workspace `TEST_COUNT` is 2741.

### P1 — Prove integration and force-model limits

- [ ] P1.1 **Check synchronized n-body stepping.** Specify when source positions and orientations are sampled within each substep. Measure energy, momentum and trajectory error for two- and many-body cases, including close encounters and unequal masses. Correct the update order if the measured behavior does not meet the stated integration contract.
- [ ] P1.2 **State accuracy limits for dissipative and rotating-frame terms.** Test drag, radiation pressure, Coriolis/centrifugal terms and tidal torque with each supported integrator. Document which terms are stage-evaluated, frozen or approximated; do not advertise conservative-force order as the order of the full dissipative system.
- [ ] P1.3 **Check piecewise gravity seams.** At every spherical-harmonic distance threshold and at the irregular-mass near/far threshold, compare acceleration and, where meaningful, its gradient on both sides. Verify source GM and point-mass GM consistency rules. Add blending or input validation only where reference calculations show a material discontinuity or mismatch.
- [ ] P1.4 **Keep diagnostics honest.** Add finite-result and degenerate-input coverage for orbital diagnostics. Clarify the assumptions of Kozai-period and mean-motion-ratio helpers; distinguish a diagnostic estimate from a resonance or evolution solver.

**P1 exit:** each supported integration/force combination has a stated error model and regression coverage; model transitions have measured bounds or an explicit documented limitation.

### P2 — Make frame and archive lifecycle deterministic

- [ ] P2.1 **Unify archive restore validation.** Confirm whether a domain archive is intended to restore only into a world with its anchor already present or to build a subtree from an empty world. Make the API documentation and implementation agree. Validate parent/level rules and metadata before applying state.
- [ ] P2.2 **Make domain restore transactional and symmetric.** On restore, apply both presence and absence of optional sector/domain metadata. Check every graph setter result. If any validation or setter fails, preserve the pre-restore world and the archive/cache entry.
- [ ] P2.3 **Define graph-edit behavior while a domain is unloaded.** Either reject edits that can invalidate unloaded cache records, or validate and update the cache as part of the edit. Add a round-trip test proving removed bodies and stale handles cannot reappear after unload/load.
- [ ] P2.4 **Validate frame semantics at persistence boundaries.** Run structural validation after decode and before commit, including domain lattice metadata, level-parent constraints, references, finite values, and frame depth. Keep checksum as corruption detection, not as a substitute for semantic validation.

**P2 exit:** save/load behavior is documented for empty and populated worlds; failed restores leave the world unchanged; unloaded cache state cannot diverge silently from the graph.

### P3 — Align host-facing contracts

- [x] P3.1 **Use one validator for C and JNI construction.** Unknown integration modes and malformed numeric settings produce the same outcome and error meaning through both entry paths; JNI mode validation and its mirror coverage landed with P0. Completed 2026-12-15.
- [ ] P3.2 **Specify per-world concurrency and destruction.** Audit the interval between handle validation, mutable access and destroy. Either enforce synchronization/lifetime protection in the handle or state and test a strict single-thread-per-world contract at every host entry.
- [ ] P3.3 **Correct and pin contract documentation.** Resolve the packed-handle comment mismatch without changing its encoding. Document that Cosmos ABI, arena layout/protocol and archive formats have independent versioning and error sources.
- [ ] P3.4 **Review recoverable unsupported cases.** Maintain an explicit capability table for nested rotating frames, cross-frame collision, domain unload semantics, and any body modes not integrated by a selected path. Unsupported combinations should return a stable error rather than a fallback approximation.

**P3 exit:** host entry points agree on validation and error semantics; handle lifetime rules are enforceable and documented; every deliberate limitation has an observable refusal path.

### P4 — Improve physical data fidelity when evidence is available

- [ ] P4.1 **Atmosphere data.** Add Mars, Titan and Jupiter tail data only with named, reviewable source tables and stated altitude ranges. Keep fitted profiles and extrapolation behavior explicit when source data is unavailable.
- [ ] P4.2 **Ephemeris reference path.** Prototype a JPL DE440/DE441 reader or another cited numerical ephemeris as an independent reference for the current Kepler builders. Compare positions and velocities over a declared time interval before changing defaults.
- [ ] P4.3 **Frame orientation.** Evaluate an IAU precession/nutation and Earth rotation model against current obliquity-only axes; publish it only with reference-date and frame-convention tests.
- [ ] P4.4 **Long-horizon tides.** Specify angular-momentum exchange and companion reaction before adding orbital circularization. Validate torque and energy/angular-momentum behavior against an analytic or published case.

**P4 exit:** a model is added only with provenance, a declared validity range, reference comparisons and a compatibility plan for saved worlds.

## Deferred ideas

The following are exploration topics, not committed delivery dates: true disk-backed domain eviction; frame-boundary auto-migration; scene interchange and Web interaction; typed Java arena views and snapshot replication; multi-world group stepping; deterministic belt spatial queries; multi-bounce/frame-aware radio; Roche-limit fragmentation; pluggable gravity sources; host-readable profiling and GPU capability negotiation. Promote an idea into the active route only when a concrete user scenario, owner, compatibility boundary and acceptance evidence are identified.

## Completion and release discipline

- Keep each plan item small enough to review independently; update its status and link the implementation log when it lands.
- For physics changes, include analytic/reference cases and invariants, not only “the entry point returned success”.
- For frame/archive changes, test success and failure atomicity, both same-frame and cross-frame cases, and restoration of optional metadata.
- For ABI or arena changes, prove generated-header consistency and protocol/version compatibility; do not repurpose existing symbols or fields.
- Run the relevant crate mirror and CI gates after implementation. If the test count changes, run `dump-metrics` and commit the generated metric with the source change.
