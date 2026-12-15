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

- [ ] P1.1 **Check synchronized n-body stepping.** Implemented a shared drifted n-body endpoint snapshot for root-frame Verlet bodies. Framed bodies still use the frozen substep-start source snapshot, and a two-/many-body energy, momentum and close-encounter convergence matrix remains outstanding.
- [x] P1.2 **State accuracy limits for dissipative and rotating-frame terms.** Documented and tested the stage/frozen-snapshot behavior: conservative order does not characterize drag, radiation, or frame terms; higher-order modes freeze initial velocity for drag/Coriolis, while centrifugal acceleration follows stage position. CPL spin torque remains opt-in and does not evolve the orbit.
- [ ] P1.3 **Check piecewise gravity seams.** Added baseline measurements and an irregular-field near/far threshold probe, corrected the SH radial derivative scale and latitude derivative recurrence, and added a degree-two C20/J2 analytic cross-check. Full threshold/gradient bounds, GM consistency rules, and any evidence-backed seam policy remain to be established.
- [x] P1.4 **Keep diagnostics honest.** Added finite/extreme/degenerate mirror cases, checked eccentricity results, log-space mean-motion calculations and ABI output validation; documented the legacy Kozai proxy and resonance-ratio limits.

**P1 exit:** each supported integration/force combination has a stated error model and regression coverage; model transitions have measured bounds or an explicit documented limitation.

### P2 — Make frame and archive lifecycle deterministic

- [x] P2.1 **Unify archive restore validation.** Domain archives now explicitly restore beneath an already existing, matching anchor; decode checks unique IDs, a single root, prior parent references, depth, and body/frame references.
- [x] P2.2 **Make domain restore transactional and symmetric.** Restore validates a cloned candidate and commits only after all frame, metadata and body checks/setters succeed; the archive/cache remains available after failure.
- [x] P2.3 **Define graph-edit behavior while a domain is unloaded.** Unloaded subtrees are frozen against edits; cache locks are refreshed after registry changes, and unload/load/removal paths have mirror coverage so removed bodies do not return from stale cache entries.
- [x] P2.4 **Validate frame semantics at persistence boundaries.** Archive decode and restore validate frame structure, handles, parent references, finite fields and bounded depth before commit. Checksums remain corruption detection only.

**P2 exit:** save/load behavior is documented for empty and populated worlds; failed restores leave the world unchanged; unloaded cache state cannot diverge silently from the graph.

### P3 — Align host-facing contracts

- [x] P3.1 **Use one validator for C and JNI construction.** Unknown integration modes and malformed numeric settings produce the same outcome and error meaning through both entry paths; JNI mode validation and its mirror coverage landed with P0. Completed 2026-12-15.
- [x] P3.2 **Specify per-world concurrency and destruction.** Documented that registry membership checks do not pin allocations: hosts must serialize all access and destruction to a given world/builder. JNI liveness probes now consult only registered addresses and do not create temporary references.
- [x] P3.3 **Correct and pin contract documentation.** Corrected the packed-handle encoding comment without changing the ABI and documented error and lifecycle semantics in the generated header/source docs.
- [ ] P3.4 **Review recoverable unsupported cases.** Frame-mode and cross-frame limitations are documented at relevant APIs, but a consolidated capability table and stable refusal-path audit for every listed combination remain outstanding.

**P3 exit:** host entry points agree on validation and error semantics; handle lifetime rules are enforceable and documented; every deliberate limitation has an observable refusal path.

### P4 — Improve physical data fidelity when evidence is available

- [ ] P4.1 **Atmosphere data.** Tightened/documented validity-range and extrapolation queries; no credible tail tables for Mars, Titan or Jupiter were adopted. Add data only with a named source and altitude range.
- [x] P4.2 **Ephemeris reference path.** Added an independent, offline DE441 Horizons comparison over four declared epochs for planetary barycenters and Sun center. This is a reference test, not a new ephemeris default or reader.
- [x] P4.3 **Frame orientation.** Quantified the old fixed-axis attitude error against an SOFA/ERFA c2t06a reference (about 119 arcsec for the pinned epoch); a versioned IAU orientation implementation remains a follow-up.
- [ ] P4.4 **Long-horizon tides.** Corrected the opt-in CPL spin torque units/sign and tested the analytic torque, synchronization deadband, and required energy/angular-momentum reaction. Orbital reaction/circularization is deliberately not implemented; a coupled long-horizon validation remains outstanding.

**P4 exit:** a model is added only with provenance, a declared validity range, reference comparisons and a compatibility plan for saved worlds.

## Deferred ideas

The following are exploration topics, not committed delivery dates: true disk-backed domain eviction; frame-boundary auto-migration; scene interchange and Web interaction; typed Java arena views and snapshot replication; multi-world group stepping; deterministic belt spatial queries; multi-bounce/frame-aware radio; Roche-limit fragmentation; pluggable gravity sources; host-readable profiling and GPU capability negotiation. Promote an idea into the active route only when a concrete user scenario, owner, compatibility boundary and acceptance evidence are identified.

## Completion and release discipline

- Keep each plan item small enough to review independently; update its status and link the implementation log when it lands.
- For physics changes, include analytic/reference cases and invariants, not only “the entry point returned success”.
- For frame/archive changes, test success and failure atomicity, both same-frame and cross-frame cases, and restoration of optional metadata.
- For ABI or arena changes, prove generated-header consistency and protocol/version compatibility; do not repurpose existing symbols or fields.
- Run the relevant crate mirror and CI gates after implementation. If the test count changes, run `dump-metrics` and commit the generated metric with the source change.
