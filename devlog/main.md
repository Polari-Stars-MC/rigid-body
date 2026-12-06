# Development Index Directory.

# Locked：

# Plans

- [POA.md](POA.md) — ideas and the live plan queue

# Logs

- [2026-12-01_21-21-33.md](logs/2026-12-01_21-21-33.md) — restore the acceptance gate after the
  structural overhaul
- [2026-12-01_23-08-18.md](logs/2026-12-01_23-08-18.md) — reject the point-less command 12 and
  prove the headers link
- [2026-12-02_09-51-56.md](logs/2026-12-02_09-51-56.md) — repair gravity paths and shared-memory safety
- [2026-12-02_10-30-00.md](logs/2026-12-02_10-30-00.md) — repair audited formula, Cosmos, Core FFI, JNI, tooling, and documentation issues
- [2026-12-02_11-20-00.md](logs/2026-12-02_11-20-00.md) — continue audited-contract repairs
- [2026-12-02_12-00-00.md](logs/2026-12-02_12-00-00.md) — complete remaining contract follow-ups
- [2026-12-02_21-21-53.md](logs/2026-12-02_21-21-53.md) — restore the `mps-cosmos` build and re-open the acceptance gate
- [2026-12-02_22-06-20.md](logs/2026-12-02_22-06-20.md) — stop the JNI surface from faulting the JVM and fix the builder use-after-free
- [2026-12-02_23-19-26.md](logs/2026-12-02_23-19-26.md) — bound every caller-supplied count before the first read
- [2026-12-03_02-40-32.md](logs/2026-12-03_02-40-32.md) — validate every world handle, integrate Cosmos attitude, fix Kepler RAAN and the high-order integrators, and put the gated ABI and the dual-header contract under CI
- [2026-12-03_12-39-58.md](logs/2026-12-03_12-39-58.md) — put multibody-joint handles into the per-world live sets so a handle minted by one world is refused by another
- [2026-12-03_13-14-18.md](logs/2026-12-03_13-14-18.md) — make mps-web build again by escaping two rsx braces that a broken temp directory had been hiding, and run xtask verify end to end
- [2026-12-03_13-21-00.md](logs/2026-12-03_13-21-00.md) — delete the dead i18n module and 404 page that a blanket allow(unused) had been hiding, and drop the allow
- [2026-12-03_15-12-40.md](logs/2026-12-03_15-12-40.md) — add a per-world Minecraft terrain material table through two new exports, leaving the published ABI untouched
- [2026-12-03_16-58-21.md](logs/2026-12-03_16-58-21.md) — compute cross-sector separation in the integer lattice and refuse separations the frame chain cannot resolve
- [2026-12-03_17-20-45.md](logs/2026-12-03_17-20-45.md) — tag runtime coordinates with their frame so a coordinate cannot be paired with the wrong one, and migrate the celestial localisation to it
- [2026-12-03_17-44-11.md](logs/2026-12-03_17-44-11.md) — rename level 5 to the stellar system it actually models and stop a barycentre from hanging off the universe
- [2026-12-03_18-14-22.md](logs/2026-12-03_18-14-22.md) — describe belts and comets as orbit families plus a seed so no body is ever stored per particle
- [2026-12-03_18-52-22.md](logs/2026-12-03_18-52-22.md) — replace the quadratic ancestor test in the cross-frame query path instead of caching a transform
- [2026-12-03_19-46-21.md](logs/2026-12-03_19-46-21.md) — give the galaxy and lattice levels a big-number form at the archive boundary while the runtime stays f64
- [2026-12-03_20-17-19.md](logs/2026-12-03_20-17-19.md) — build a star system from its stars so the barycentre and the S-type/P-type origin are derived instead of arranged by hand
- [2026-12-03_20-28-58.md](logs/2026-12-03_20-28-58.md) — validate the graph's barycentre/stellar-system pairing as a whole-graph report instead of a construction rule
- [2026-12-03_20-35-53.md](logs/2026-12-03_20-35-53.md) — route the last four bare frame/coordinate pairs in the source localisation through Anchored
- [2026-12-03_20-48-47.md](logs/2026-12-03_20-48-47.md) — accept the shared-type header guard from the CI session and regenerate the headers so they match their own sources again
- [2026-12-03_21-10-22.md](logs/2026-12-03_21-10-22.md) — expose belt sampling and star-system construction to the C ABI as six additive exports
- [2026-12-03_21-49-12.md](logs/2026-12-03_21-49-12.md) — keep an exact frame anchor beside the f64 origin in domain archives (format v6) and expose it through the C ABI
- [2026-12-03_22-45-27.md](logs/2026-12-03_22-45-27.md) — store what a body is as a declared class, archive it in format v7 and expose it through the C ABI
- [2026-12-04_00-33-33.md](logs/2026-12-04_00-33-33.md) — bring the whole-world snapshot to format v7 with the same anchor and class sections, and converge the frame-local state onto Anchored
- [2026-12-04_00-54-12.md](logs/2026-12-04_00-54-12.md) — make the frame-local state a single tagged coordinate so its frame and position can no longer be separated
- [2026-12-04_10-09-02.md](logs/2026-12-04_10-09-02.md) — give every crate its own CI and test folder, and stop the world handle check from reading freed memory
- [2026-12-04_14-24-02.md](logs/2026-12-04_14-24-02.md) — harden the mps-web audit to seven checks and correct the ABI the pages documented
- [2026-12-04_16-32-19.md](logs/2026-12-04_16-32-19.md) - move the world gate into the handle, publish a lock-free pose mirror, add a force ingress, and schedule the end-of-step sinks by declared access
- [2026-12-04_18-34-37.md](logs/2026-12-04_18-34-37.md) - give the access set a body shard dimension so disjoint shard writers can hold the scheduler at once
- [2026-12-04_18-46-24.md](logs/2026-12-04_18-46-24.md) - bump the vendored rapier submodule to the shard split-view API so per-body work can be written per shard
- [2026-12-05_09-14-03.md](logs/2026-12-05_09-14-03.md) - bump the vendored rapier submodule for the particle pipeline and expose its switches, statistics, SoA read-back and force fields through the C ABI
- [2026-12-06_03-44-22.md](logs/2026-12-06_03-44-22.md) - bump the vendored rapier submodule for the soft-body pipeline, expose its push/pop, strain limiter, GPU latches, force cancellation, per-step budget, statistics, SoA read-back and force registries through the C ABI, and rebuild every soft body from the rest pose it was created in
- [2026-12-06_10-43-22.md](logs/2026-12-06_10-43-22.md) - expose the soft-body pipeline through 37 JNI entries, fix the JNI dense-id mapping that turned soft-body id 0 into -1, and add a Java fixture that exercises the new surface end to end
- [2026-12-06_12-24-55.md](logs/2026-12-06_12-24-55.md) - split the 3,858-line JNI surface into a crate / purpose / domain tree, keep every entry verbatim and the crate-root re-exports, and teach the JNI counters and guards to walk the tree
- [2026-12-06_18-51-43.md](logs/2026-12-06_18-51-43.md) - collapse 31 duplicated numeric helpers (the per-module finite_3..6 guards, five write_out copies, and the cosmos archive codec pair) into the shared math and domain_store implementations without touching any public API or metric
- [2026-12-06_19-53-44.md](logs/2026-12-06_19-53-44.md) - give both shared-memory arenas one command protocol v3 (64-byte slot, one numbering, quaternions for SetPose/SetRotation, a working AddForceAtPoint, and the new SetRotationAxisAngle/SetAngularVelocity/ApplyImpulseAtPoint commands), require a host protocol handshake in the header flags, reject and count what cannot be applied instead of dropping it, and add a cross-crate parity guard
- [2026-12-06_21-07-47.md](logs/2026-12-06_21-07-47.md) - add the JNI mirror of the SPH particle pipeline and the Tyndall spectral surface (48 entries with a guard test file), regenerate the metrics, and rewrite both READMEs as summary-first documents with Java worked examples and a dust-cloud spectrum-bench project
- [2026-12-06_22-07-07.md](logs/2026-12-06_22-07-07.md) - split both shared-memory arenas into host-mappable 1 GiB segments so one logical arena can exceed the 2 GiB `ByteBuffer` ceiling, with the logical layout, slot strides and command protocol v3 untouched, eight additive segment accessors per crate (C ABI + JNI), a body/handle range per segment, header `flags` bit 0 marking a multi-mapping arena, capacity caps raised to 1e8 slots and a 1 TiB total, and a core/cosmos plan-parity guard

log: 2026-12-01 21:21:33 — restore the acceptance gate: Rust web audit, capability map removed, docs guards retargeted.
log: 2026-12-01 23:08:18 — command 12 now reports ERR_UNSUPPORTED instead of applying at the centre of mass, and a link-time guard proves every header-declared symbol exists in the default build.
log: 2026-12-02 09:51:56 — fix spherical gravity, 3D Barnes–Hut, rotating-frame integration, backend reporting, and shared-memory validation.
log: 2026-12-02 10:30:00 — repair audited formula, Cosmos, Core FFI, JNI, tooling, and documentation boundary issues.
log: 2026-12-02 11:20:00 — continue audited-contract repairs: formula consolidation, JNI fixture guards, archive compatibility, and P3 surface tests.
log: 2026-12-02 12:00:00 — complete remaining contract follow-ups: Cosmos references, P3 tests, archive compatibility, and JNI coverage.
log: 2026-12-02 21:21:53 — make `mps-cosmos` compile again by giving `AccelContext::celestial_positions` its per-source `Option` type, add the cross-root degradation test, clear the five clippy blockers, and regenerate the headers and metrics.
log: 2026-12-02 22:06:20 — route every by-value JNI pointer argument through a null guard so a bad `long` returns `ERR_NULL_POINTER` instead of faulting the JVM, and transform the builder in place in `cosmosBuilderLockTranslations` so the Java-side handle stops dangling.
log: 2026-12-02 23:19:26 — cap the SPH, Miner's-ratio and Voronoi-seed counts in core, reject negative JNI counts instead of casting them to `u32`, and length-check the `byte[]` voxel entries so a short array cannot be walked past its end.
log: 2026-12-03 02:40:32 — route all 440 world-handle accesses and all 401 JNI `long world` arguments through one validated, locked entry point, make `world_destroy` refuse a second free, integrate Cosmos rigid-body attitude, persist angular velocity in a v5 domain archive while refusing to save an unreadable world archive, fix the Kepler RAAN `NaN` and the 15-stage 8th-order coefficients, replace the fabricated post-Newtonian term, unify the arena macros that made the two generated headers conflict, give `gen-java` a real `repr(C)` layout solver, document the feature-gated exports in the generated header, translate the `mps-jni`/`mps-ffm`/`xtask`/`mps-bindgen-macro`/`mps-core` comments to English behind a ratchet, and gate the feature-only ABI, the nightly drift suite, Miri and ASAN in CI.
log: 2026-12-03 12:39:58 — put multibody-joint handles into the same per-world live sets as bodies, colliders and impulse joints, so a handle minted by one world is refused by another instead of silently addressing whatever joint occupies that slot, with a regression test that also documents the residual identical-handle case that only a world-tagged ABI can close.
log: 2026-12-03 13:14:18 — escape the two unescaped braces that made the docs page unparseable so mps-web builds again, and record that the "ring cannot build" blocker was really a linker temp path outside the workspace, after which xtask verify passes all ten steps locally.
log: 2026-12-03 13:21:00 — remove the dead i18n module and 404 page plus eleven stale imports that mps-web's blanket allow(unused) was hiding, leaving only the non_snake_case exemption the page builders need.
log: 2026-12-03 15:12:40 — add world_set_global_tables and world_terrain_collider_builder_create so two worlds can hold different terrain material tables, factoring the decode path behind _with variants instead of changing the published signatures.
log: 2026-12-03 16:58:21 — route cross-sector separation through the exact integer lattice so a far galaxy origin cancels in integers instead of f64, and return COSMOS_FRAME_PRECISION_EXHAUSTED instead of a plausible number when the shared ancestor cannot resolve the requested separation.
log: 2026-12-03 17:20:45 — introduce Anchored (a Position tagged with its FrameId) with separation_of/to_frame/lift_to on FrameGraph, and migrate the celestial localisation so a source frame cannot be silently paired with the wrong coordinate.
log: 2026-12-03 17:44:11 — rename FrameLevel::Star to StellarSystem (ordinal unchanged, old name kept as an alias) with COSMOS_LEVEL_STELLAR_SYSTEM in the ABI, document that a star is an anchor inside the system rather than a level, and reject a barycentre that hangs from anything but a galaxy or sector.
log: 2026-12-03 18:14:22 — add BeltSpec/CometOrbit so a belt is an orbit family plus a seed and every body is derived on demand (deterministic per index, budgeted near-field sampling, no per-particle coordinates and no extra frame level).
log: 2026-12-03 18:52:22 — make nearest_common_ancestor walk both frames up together instead of re-testing ancestry per candidate, turning every cross-frame query from O(d^2) into O(d) with no cached state to invalidate.
log: 2026-12-03 19:46:21 — add the storage boundary (fixed-scale decimal micrometres for the galaxy, unbounded integers for the domain and sector lattices) so a save file can carry the upper frames without putting big numbers in the runtime path.
log: 2026-12-03 20:17:19 — add StarSystem::build and attach_planet so a multiple-star system derives its mass-weighted barycentre, sits the stellar-system frame on it at a zero origin, and encodes S-type versus P-type as the planet frame origin.
log: 2026-12-03 20:28:58 — add FrameGraph::validate_structure, which reports a dangling barycentre, a stellar system off its barycentre, a sector outside a galaxy and a level ordering violation, so the pairing rules are checked on demand instead of rejecting a half-built graph.
log: 2026-12-03 20:35:53 — migrate the remaining source-localisation call sites to Anchored so no (frame, coordinate) pair travels as two arguments and the root frame is named rather than implied.
log: 2026-12-03 20:48:47 — take in the shared Vec3 include guard that lets both published headers coexist in one translation unit, fix the CI audio and audit-permission failures, and regenerate the headers so the checked-in files match a fresh build again.
log: 2026-12-03 21:10:22 — add six additive C exports for belt sampling and star-system construction, with the star anchor derived by the same Rust helper the builder uses so the host cannot invent a different origin.
log: 2026-12-03 21:49:12 — bump the domain archive to v6 so a frame can carry an exact big-number anchor beside its f64 origin, report the rounding the runtime applies, and let a host set and read that anchor through two additive C exports.
log: 2026-12-03 22:45:27 — add a stored BodyClass per body (authoritative over the frame, contradictions reported not enforced), archive it as domain format v7 with a lost-flag, and expose set/get through two additive C exports.
log: 2026-12-04 00:33:33 — give the whole-world snapshot the same exact-anchor and declared-class sections as the domain archive (world format v7) and route the frame-local write path plus two hot paths through Anchored.
log: 2026-12-04 00:54:12 — remove the frame and position fields from FrameLocalState so the pair cannot be separated, migrating 64 call sites with the compiler as the oracle and leaving the coordinate settable but not the frame.
log: 2026-12-04 10:09:02 — replace the single CI with one path-filtered workflow per crate that reruns its upstream tests, split mps-test into one feature-gated folder per crate, and validate world handles through a live-handle registry with never-reused 16-byte shells so a destroyed or forged handle is rejected without reading freed memory.
log: 2026-12-04 14:24:02 — grow `xtask web-audit` from four checks to seven (sidebar `NAV` reachability, duplicate ids, unused Fluent keys, and ABI symbols across every page rather than `api.rs` alone), correct the ABI the pages documented (`rigid_body_create_dynamic` never existed and `batch.rs` pointed at a private method), remove 46 Fluent keys no page could request, and replace the home page's hand-written "300+" with a generated `FORMULA_FN_COUNT`.
log: 2026-12-04 16:32:19 - move the world gate inline into the handle, replace the global registry read lock with a lock-free address table, add an opt-in step-end pose mirror that reads without the gate, and route the end-of-step sinks through a declarative access-set scheduler so disjoint writers can run concurrently.
log: 2026-12-04 18:34:37 - add a body shard dimension to the scheduler's access set so two disjoint shard writers can be held at the same time, and land the matching split-view API in the vendored rapier submodule
log: 2026-12-04 18:46:24 - bump rapier to c43f4574 for the shard split views, unblocking per-shard force analysis in the main repository
log: 2026-12-05 09:14:03 - bump rapier to e669d9a6 for the particle pipeline and expose its stack modes, SIMD/parallel switches, GPU latches, statistics, SoA read-back and force fields through 33 additive C exports covered by 16 mirror tests.
log: 2026-12-06 03:44:22 - bump rapier to a40271a6 for the soft-body pipeline and expose its push/pop, strain limiter, GPU latches, force cancellation, per-step budget, statistics, SoA read-back and force registries through 37 additive C exports, and give every rebuilt soft body the rest pose it was created in (state blob version 3)
log: 2026-12-06 10:43:22 - expose the soft-body pipeline through 37 JNI entries, fix the JNI dense-id mapping that turned soft-body id 0 into -1, and add a Java fixture that exercises the new surface end to end
log: 2026-12-06 12:24:55 - split the 3,858-line JNI surface into a crate / purpose / domain tree of 119 files while keeping every entry verbatim and the crate-root re-exports flat, and teach the JNI counters and guards to walk the tree.
log: 2026-12-06 18:51:43 - fold the duplicated numeric helpers into one implementation each (a macro-generated finite_2..finite_7 family, the shared write_out, and the cosmos archive codec), and record the 122 scientists forwards that still need a metric decision.
log: 2026-12-06 19:53:44 - unify the two shared-memory command rings into one command protocol v3 (64-byte slot, one numbering, quaternions for SetPose/SetRotation, working AddForceAtPoint, new SetRotationAxisAngle/SetAngularVelocity/ApplyImpulseAtPoint), require a host handshake in the header flags, reject and count what cannot be applied instead of dropping it, and add a cross-crate parity guard.
log: 2026-12-06 21:07:47 - add a JNI mirror for the SPH particle pipeline and the Tyndall spectral surface (48 entries: fluid creation, pipeline/GPU switches, force-field registries, SoA and report read-back, scattering read-out) with a guard test file, regenerate the metrics, and rewrite both READMEs as summary-first documents with fourteen Java worked examples and a dust-cloud spectrum-bench project.
log: 2026-12-06 22:07:07 - split both shared-memory arenas into host-mappable 1 GiB segments so one logical arena can exceed the 2 GiB ByteBuffer ceiling: keep the logical layout, slot strides and command protocol v3 untouched, add eight additive segment accessors per crate (C ABI + JNI) with a body/handle range per segment, mark a multi-mapping arena with header flags bit 0, raise the capacity caps to 1e8 slots and the total cap to 1 TiB, refuse a JNI mapping above i32::MAX instead of returning a bare null, and pin the plan with nine tests including a core/cosmos parity guard.
