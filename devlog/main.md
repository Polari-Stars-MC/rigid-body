# Development Index Directory.

# Locked:

# Maps

- [agent-map.md](agent-map.md) — crate-first index; one page per crate under `agent-map/`
- [agent-map-zh.md](agent-map-zh.md) — 中文版索引；同样的结构，一个 crate 一页（`agent-map-zh/`）
- [AGENTS-zh.md](../AGENTS-zh.md) — AGENTS.md 的中文译本（非入口；规则冲突时以原文为准）

# Plans

- [POA.md](POA.md) — ideas and the live plan queue
- [Cosmos frame capabilities](cosmos-frame-capabilities.md) — stable refusal codes and filtered/frozen behavior
- [Dispatcher checkpoint](agent-ckpt.md) — pending reviews and verification notes

# Reports

- [reports/2026-12-18_gpu-f64-vulkan.md](reports/2026-12-18_gpu-f64-vulkan.md) — f64-only GPU contract v2, one raw-Vulkan backend, and the removal of the four f32 backends

- [reports/2026-12-18_gpu-java-zero-copy.md](reports/2026-12-18_gpu-java-zero-copy.md) — a host-visible GPU region for zero-copy Java reads, with import and export gated on probed Vulkan extensions

- [reports/2026-12-12_deep-audit.md](reports/2026-12-12_deep-audit.md) — eight-agent audit of the whole workspace plus six eight-agent fix rounds

# Logs

- [2026-12-18_12-01-02.md](logs/2026-12-18_12-01-02.md) — restore Ascend NPU acceleration on the f64 contract with three f32 limbs
- [2026-12-16_22-05-09.md](logs/2026-12-16_22-05-09.md) — replace large retired Cosmos shells with compact handle shells and add GPU mirror guards
- [2026-12-16_20-40-13.md](logs/2026-12-16_20-40-13.md) — complete exact domain separation, framed arena authority, velocity rebasing, handle quarantine and JNI ledger checks
- [2026-12-16_15-20-43.md](logs/2026-12-16_15-20-43.md) — repair formula, force-queue, frame, JNI and lifecycle contracts through parallel audits and reviewed implementation
- [2026-12-16_10-40-40.md](logs/2026-12-16_10-40-40.md) — fix the 10R gravity seam, preserve nested domain-cache state, and document host capability boundaries
- [2026-12-15_22-57-33.md](logs/2026-12-15_22-57-33.md) — advance P1–P4 with synchronized Verlet endpoints, archive guards, host contract notes, gravity diagnostics and cited ephemeris comparisons
- [2026-12-15_20-10-42.md](logs/2026-12-15_20-10-42.md) — preserve frame-aware force precision, reject invalid integration writebacks, align JNI construction validation, and close P0
- [2026-12-14_02-06-03.md](logs/2026-12-14_02-06-03.md) — explicit integration with an unresolved drag center
- [2026-12-14_01-54-25.md](logs/2026-12-14_01-54-25.md) — compute the radial and latitude components of zonal gravity
- [2026-12-14_01-33-33.md](logs/2026-12-14_01-33-33.md) — preserve parallel forces when the atmospheric center is unavailable
- [2026-12-03_02-40-32.md](logs/2026-12-03_02-40-32.md) — validate every world handle; one sweep over ABI, Cosmos and CI
- [2026-12-03_12-39-58.md](logs/2026-12-03_12-39-58.md) — put multibody-joint handles into the per-world live sets
- [2026-12-03_13-14-18.md](logs/2026-12-03_13-14-18.md) — make mps-web build again by escaping two rsx braces
- [2026-12-03_13-21-00.md](logs/2026-12-03_13-21-00.md) — delete the dead i18n module and drop the blanket allow(unused)
- [2026-12-03_15-12-40.md](logs/2026-12-03_15-12-40.md) — add a per-world Minecraft terrain material table
- [2026-12-03_16-58-21.md](logs/2026-12-03_16-58-21.md) — compute cross-sector separation in the integer lattice
- [2026-12-03_17-20-45.md](logs/2026-12-03_17-20-45.md) — tag coordinates with their frame through Anchored
- [2026-12-03_17-44-11.md](logs/2026-12-03_17-44-11.md) — rename level 5 to StellarSystem and constrain barycentre parents
- [2026-12-03_18-14-22.md](logs/2026-12-03_18-14-22.md) — describe belts and comets as orbit families plus a seed
- [2026-12-03_18-52-22.md](logs/2026-12-03_18-52-22.md) — replace the quadratic ancestor test with a linear walk
- [2026-12-03_19-46-21.md](logs/2026-12-03_19-46-21.md) — give the upper frames a big-number archive form
- [2026-12-03_20-17-19.md](logs/2026-12-03_20-17-19.md) — derive the barycentre and the planet origin from the stars
- [2026-12-03_20-28-58.md](logs/2026-12-03_20-28-58.md) — report the barycentre/stellar-system pairing as a whole-graph check
- [2026-12-03_20-35-53.md](logs/2026-12-03_20-35-53.md) — route the last bare frame/coordinate pairs through Anchored
- [2026-12-03_20-48-47.md](logs/2026-12-03_20-48-47.md) — accept the shared Vec3 header guard and regenerate the headers
- [2026-12-03_21-10-22.md](logs/2026-12-03_21-10-22.md) — expose belt sampling and star-system construction as six exports
- [2026-12-03_21-49-12.md](logs/2026-12-03_21-49-12.md) — add an exact frame anchor to domain archives (format v6)
- [2026-12-03_22-45-27.md](logs/2026-12-03_22-45-27.md) — store a declared BodyClass and archive it in format v7
- [2026-12-04_00-33-33.md](logs/2026-12-04_00-33-33.md) — bring the whole-world snapshot to format v7
- [2026-12-04_00-54-12.md](logs/2026-12-04_00-54-12.md) — make the frame-local state a single tagged coordinate
- [2026-12-04_10-09-02.md](logs/2026-12-04_10-09-02.md) — give every crate its own CI and test folder; harden the handle check
- [2026-12-04_14-24-02.md](logs/2026-12-04_14-24-02.md) — harden the web audit to seven checks and correct the documented ABI
- [2026-12-04_16-32-19.md](logs/2026-12-04_16-32-19.md) — move the world gate into the handle and add a lock-free pose mirror
- [2026-12-04_18-34-37.md](logs/2026-12-04_18-34-37.md) — add a body shard dimension to the scheduler access set
- [2026-12-04_18-46-24.md](logs/2026-12-04_18-46-24.md) — bump rapier for the shard split views
- [2026-12-05_09-14-03.md](logs/2026-12-05_09-14-03.md) — bump rapier for the particle pipeline and expose 33 exports
- [2026-12-06_03-44-22.md](logs/2026-12-06_03-44-22.md) — bump rapier for the soft-body pipeline and expose 37 exports
- [2026-12-06_10-43-22.md](logs/2026-12-06_10-43-22.md) — expose the soft-body pipeline through 37 JNI entries
- [2026-12-06_12-24-55.md](logs/2026-12-06_12-24-55.md) — split the 3,858-line JNI surface into a crate/purpose/domain tree
- [2026-12-06_18-51-43.md](logs/2026-12-06_18-51-43.md) — fold 31 duplicated numeric helpers into one implementation each
- [2026-12-06_19-53-44.md](logs/2026-12-06_19-53-44.md) — unify both shared-memory arenas on command protocol v3
- [2026-12-06_21-07-47.md](logs/2026-12-06_21-07-47.md) — add the JNI SPH mirror, the Tyndall surface and summary-first READMEs
- [2026-12-06_22-07-07.md](logs/2026-12-06_22-07-07.md) — split both arenas into 1 GiB segments to pass the ByteBuffer ceiling
- [2026-12-06_22-22-53.md](logs/2026-12-06_22-22-53.md) — add the solar-system lessons with moon gravity and the Hill radius
- [2026-12-06_22-37-18.md](logs/2026-12-06_22-37-18.md) — add the binary-system and hierarchical-triple lessons
- [2026-12-06_22-49-11.md](logs/2026-12-06_22-49-11.md) — expose belt sampling through JNI and add the asteroid-belt lesson
- [2026-12-06_23-28-47.md](logs/2026-12-06_23-28-47.md) — add the chained-slingshot and n-star-ring-preview lessons
- [2026-12-06_23-53-34.md](logs/2026-12-06_23-53-34.md) — add the Hou Yi lesson
- [2026-12-07_00-06-02.md](logs/2026-12-07_00-06-02.md) — extend the Hou Yi lesson with the sqrt(N) laws
- [2026-12-07_00-18-12.md](logs/2026-12-07_00-18-12.md) — deprecate the audit-repair logs and compact this index
- [2026-12-07_02-06-24.md](logs/2026-12-07_02-06-24.md) — refuse re-entrant world calls and move 13 nesting sites onto borrows
- [2026-12-07_11-37-49.md](logs/2026-12-07_11-37-49.md) - move every GPU stage into four loadable libraries opened by dlopen, add reason 10 and the JNI registration entries, drop the gpu cargo feature
- [2026-12-07_14-30-39.md](logs/2026-12-07_14-30-39.md) - add the Huawei backends: mps-cann (Ascend NPU through CANN, kernels from MPS_CANN_KERNEL or built with ccec) and mps-opencl (Kirin/Maleoon and any OpenCL 1.2+ device), wire both into the dispatcher and prove the whole loadable stack with a device/CPU parity test
- [2026-12-07_19-21-55.md](logs/2026-12-07_19-21-55.md) - fix the silent-loss and wrong-number defects a three-way audit found: parented batch inserts every collider, JNI radio ids decode as bit patterns, J3 matches the gradient of its potential, soft-body topology and every enum tag are validated, non-finite scalars no longer cross the C ABI as success, and the acceptance gate stops reporting green when its toolchain is missing
- [2026-12-07_20-42-33.md](logs/2026-12-07_20-42-33.md) - fly a Saturn-V-class three-stage rocket to a 200 km orbit end to end (constant mass with thrust scaled by m0/m so the variable-mass dv is exact, staging as world rebuilds, thrust through the arena ring), assert the ideal/delivered/required dv ledger and one-coast angular-momentum conservation, and document it in both READMEs
- [2026-12-07_21-28-52.md](logs/2026-12-07_21-28-52.md) - replace the single-exponential atmosphere with the US Standard Atmosphere 1976 (seven layers plus the tabulated upper atmosphere, a new additive C export), move both perturbation paths onto one model-selecting entry and guard them against divergence, and re-baseline the launch test and both READMEs
- [2026-12-07_22-38-25.md](logs/2026-12-07_22-38-25.md) - wire the F10.7 solar-activity modulation into the drag path as an off-by-default world switch (bit-identical when unset, 10.38x density change for a 70 to 200 sfu swing when set), add the additive C and JNI entries, clear it on restore, and correct the README scale table to the generated metrics
- [2026-12-07_23-54-33.md](logs/2026-12-07_23-54-33.md) - port the four additive entries the fast-interaction branch had and we lacked (batch point forces with ForceAtPointRequest, the four clear-user-force/torque-after-step switches with their existing defaults, rigid_body_set_next_kinematic_rotation and world_collision_event_capacity) on our own handle guards, leaving its arena replacement, AGENTS.md and the fork alone
- [2026-12-08_00-59-15.md](logs/2026-12-08_00-59-15.md) - extract the shared-memory arena protocol into a new dependency-free `mps-arena` crate (header, command ring, segmented layout, hole bookkeeping, wire format with an `ArenaSpec` for the per-crate numbers) with `mps-core` becoming an adapter and the generated header byte-identical, and add `world_update_body_poses_behind` with a shard-parallel pose writer that is bit-identical to the serial path
- [2026-12-08_01-58-31.md](logs/2026-12-08_01-58-31.md) - finish the arena protocol extraction by moving mps-cosmos onto mps-arena (arena.rs 1270 to 806 lines, ffi.rs and world.rs untouched, cosmos.h comments only) and make the five optional arena regions genuinely optional so mps-core keeps a byte-identical layout while cosmos returns to its pre-migration size
- [2026-12-08_02-45-36.md](logs/2026-12-08_02-45-36.md) - add mps-unsafe, the metadata surface and generated Java accessor that let a JDK 8 or Android host read and drive the shared arenas through sun.misc.Unsafe (a new generated mps_unsafe.h, two hand-written Java classes including the command-ring and seqlock paths, and cross-crate tests pinning the published body-slot layout to the real writers)
- [2026-12-08_12-19-26.md](logs/2026-12-08_12-19-26.md) - publish joint records and a frame generation inside the existing arena (a 160-byte core header, version 4, a 128-byte seqlock joint slot appended last so no old offset moves), and publish the body-slot base at offset 152 so a host never hardcodes a header size again
- [2026-12-08_13-30-24.md](logs/2026-12-08_13-30-24.md) - stop the GitHub Actions cache from filling the 10 GB quota: every rust-cache step becomes registry-only and saves on the default branch alone, the five crate workflows share one entry, and a scheduled cache-prune job deletes pull-request and week-old entries
- [2026-12-08_14-59-13.md](logs/2026-12-08_14-59-13.md) - sync the field design from the fast-interaction branch's new frame writer: the body slot carries the rotation it never published, the rarely-read per-body fields move to an optional 64-byte cold region, and the header grows to 176 bytes at arena version 5
- [2026-12-08_15-29-58.md](logs/2026-12-08_15-29-58.md) - fix the cache-prune filter so it cannot delete the default branch's caches, because gh renders the ref as main on some versions and the old comparison only knew the REST spelling
- [2026-12-08_16-57-35.md](logs/2026-12-08_16-57-35.md) - add per-body change detection to the shared arena (a flags word at +128, arena version 6, body slot 144 bytes) so a host can skip re-uploading bodies whose published payload is byte-identical to the previous frame, on both the hot slot and the existing cold flags word
- [2026-12-08_20-22-28.md](logs/2026-12-08_20-22-28.md) - finish change detection for the other two record families (collider slot 80 to 96 bytes with a flags word, joint record reusing bit2 of the word it already had) and replace the inferred force-region rule with an explicit ArenaSpec collider_side flag, all on one shared compare-then-publish helper (arena version 7)
- [2026-12-08_22-08-14.md](logs/2026-12-08_22-08-14.md) - add the access-mode bundle: a zero-dependency mps-mode-abi contract, mps_arena.dll and mps_unsafe.dll each exporting their own versioned descriptor symbol, and a probe in the host library that searches its own directory then MPS_MODE_PATH and exposes modesEnabled/modeAvailable/modeContractVersion, with one symbol per mode so both libraries link into one binary
- [2026-12-09_00-16-59.md](logs/2026-12-09_00-16-59.md) - make the arena strippable at build time (an arena feature on by default, fifteen entries that refuse with ERR_UNSUPPORTED when off, and a mode probe that now needs the code compiled in as well as the library present), cover the collider path a host actually uses, and replace two Java declaration parsers with one canonical list plus a full-signature guard that also exposed the published JNI count being one too high
- [2026-12-09_09-20-00.md](logs/2026-12-09_09-20-00.md) - split each Java smoke fixture into MPSNative.java (declarations only, still the class the JNI export names require) and MPSTest.java (the program), update the CI runner and both README examples to the new entry point, and extend the guard with two structural assertions proven alive
- [2026-12-09_11-44-21.md](logs/2026-12-09_11-44-21.md) - run each workflow's own fmt and clippy command and fix the two jobs that were red: the mps-test cosmos feature was missing the arena and core dependencies its mirror now uses, and the stripped clippy gate rejected thirteen needless returns in the arena fallbacks
- [2026-12-09_14-25-45.md](logs/2026-12-09_14-25-45.md) - give the cosmos C surface the two things it never had (a body lifecycle with a teardown that covers the frame scope, the n-body mass, the radio reflector, the per-slot tables, the domain cache and the arena slot, plus eleven flight entries that export only what the layer can honestly claim) and add fitted Mars, Titan and Jupiter atmosphere models beside the Earth standard, with the formula enum kept out of both C headers
- [2026-12-09_16-20-00.md](logs/2026-12-09_16-20-00.md) - give the cosmos arena the cross-slot frame generation and the per-body changed bit inside the sizes version 4 already published (header 112, slot padding 152, no offset moved), reusing mps_arena's own comparison by publishing it, and teach the flavour-aware Java accessor to speak v5
- [2026-12-09_20-32-58.md](logs/2026-12-09_20-32-58.md) - close seven open items (tail-rotor boom arm so hover trim converges, a world-level planet override, the Mars row derived from the model, two Java fixtures, one-word ingress publication, content-addressed GPU images) and fix parry's `chain_method!` so `cargo fmt --all --check` is green for the first time
- [2026-12-09_22-30-00.md](logs/2026-12-09_22-30-00.md) - give the planetary atmospheres a shared log-linear tail table (data still to come, sources named), finish the English-only comment rule by making the guard ignore string literals (and repair 1054 characters of ANSI damage it had been counting as Chinese), and make the arena publisher record-driven so a loadable library can actually publish a frame, proven by byte-identical slots on both paths
- [2026-12-10_02-18-40.md](logs/2026-12-10_02-18-40.md) - extend the record-driven publisher to collider and joint records (contract v3, one frame for all three regions, byte-identical to the in-tree writer) and turn the NASA Glenn Mars model found by a real browser search into an independent cross-check, with the Titan and Jupiter negatives recorded
- [2026-12-08_22-10-59.md](logs/2026-12-08_22-10-59.md) - the correction that made the bundle shippable: one descriptor symbol per mode (`mps_arena_mode_descriptor_v1`, `mps_unsafe_mode_descriptor_v1`) with a `descriptor_symbol(mode)` table, the `mode-bundle` feature removed from both crates, `mps-unsafe`'s typed export restored behind one cbindgen `export.exclude` entry, the probe resolving the symbol of the mode it probes, and `cargo test --workspace --exclude mps-web --lib` linking again
- [2026-12-11_21-49-43.md](logs/2026-12-11_21-49-43.md) - implement all 22 items of the full-project scan plan in three sub-agent rounds: the formula copy that lost the monopole term, the JNI and GPU panic barriers, the cosmos diagnostics exits and English frame names, the fixed-step accumulator and the per-step passes, the README and metrics automation, the i18n and docs guards, the abi-audit gate, and the value fixes, with every new symbol additive and both headers checked declaration by declaration
- [2026-12-13_02-05-36.md](logs/2026-12-13_02-05-36.md) - audit the whole workspace and repair two rounds with eight sub-agents each: the Earth S table layout, builder and built-object double frees, GPU loss classification and backend mapping, scheduler read-read exclusion, recording and cross-validation wiring, arena seqlock ordering and stride hardening, flight double integration and trim inertia, cosmos archive v8, GPU lifecycle and kernel bounds, and the tests that only called an entry point (TEST_COUNT 2572 to 2624)
- [2026-12-13_08-55-05.md](logs/2026-12-13_08-55-05.md) - third repair round: fix the documentation site's replay table, library name, per-family counts and translations; trigger the guards on documentation changes and run the metrics, ABI and README gates in CI; give the RapierForce path flight-body ownership and extend the world archive to v9 with flight and radio; register the remaining handle families and add controller, body and joint read-back entries with JNI and Java coverage; add previous-tick mirror interpolation and the JNI diagnostics entries; verify c907 on an isolated checkout (TEST_COUNT 2624 to 2653)
- [2026-12-13_11-30-26.md](logs/2026-12-13_11-30-26.md) - fourth repair round: add the principal-inertia override with cosmos ABI 7, complete the mirror and ingress control plane in JNI, implement the push listeners behind a daemon-attached trampoline, make the fixed-step clamp drop instead of bank, skip static AABB work and per-step topology hashing, cap hail impacts, build anvilkit soft bodies from the collider extents, fix the cosmos domain/sector/frame-group/root-offset edges and the formula phase-change and epsilon family, and cover soft and rigid device parity (TEST_COUNT 2653 to 2698)
- [2026-12-13_18-57-45.md](logs/2026-12-13_18-57-45.md) - fifth repair round: expose the flight controller to Java, map Object parameters in the JNI generator so the event listeners can be declared, add one atomic arena descriptor with a publication epoch, tighten JNI count/capacity/handle arguments, document the reserved soft-body entries and the interaction path, add the satellite frame level, and ship the in-browser replay decoder (TEST_COUNT 2698 to 2717)
- [2026-12-13_20-43-48.md](logs/2026-12-13_20-43-48.md) - sixth round: add the soft-body GPU adapter policy to the submodule and the host entry, expose the satellite frame constructor through C and JNI with cosmos ABI 8, ship a single-file Java quickstart with a copy-paste recipe, document the parentless collider, and make a stale JNI world destroy report the same code as the C entry (TEST_COUNT 2717 to 2721)

# Deprecated logs

The nine files below are kept on disk for the record but are no longer part of the live index.
They document the first, piecemeal repair pass over the deep-audit findings; every one of them was
a partial pass over a subsystem that the single sweep in `2026-12-03_02-40-32` later re-validated as
a whole (all 440 world-handle accesses and 401 JNI `long world` arguments through one entry point,
the Kepler RAAN, the 15-stage 8th-order coefficients, the generated headers and the CI gates), so
none of them describes the current state of anything. Read them as the history of how the audit was
worked down, not as design references.

What still binds the code today, and is the reason they are kept:

- Unsupported or unrepresentable input reports a code (`ERR_UNSUPPORTED`,
  `COSMOS_FRAME_PRECISION_EXHAUSTED`) instead of silently applying or returning a plausible number.
- Every caller-supplied count is bounded before the first read: negative JNI counts are rejected
  rather than cast to `u32`, and `byte[]` entries are length-checked so a short array cannot be
  walked past its end.
- A by-value JNI pointer argument is null-guarded, so a bad `long` returns `ERR_NULL_POINTER`
  instead of faulting the JVM.
- The default workspace must build and link: `mps-cosmos` compiles without the feature set, and a
  link-time guard proves every header-declared symbol exists.
- Generated artifacts (headers, metrics) are regenerated from their sources, never hand-edited.

- [2026-12-01_21-21-33.md](logs/2026-12-01_21-21-33.md) — restore the acceptance gate (DEPRECATED)
- [2026-12-01_23-08-18.md](logs/2026-12-01_23-08-18.md) — reject command 12 and prove the headers link (DEPRECATED)
- [2026-12-02_09-51-56.md](logs/2026-12-02_09-51-56.md) — repair gravity paths and shared-memory safety (DEPRECATED)
- [2026-12-02_10-30-00.md](logs/2026-12-02_10-30-00.md) — repair audited formula, Cosmos, FFI, JNI and docs issues (DEPRECATED)
- [2026-12-02_11-20-00.md](logs/2026-12-02_11-20-00.md) — continue the audited-contract repairs (DEPRECATED)
- [2026-12-02_12-00-00.md](logs/2026-12-02_12-00-00.md) — complete the remaining contract follow-ups (DEPRECATED)
- [2026-12-02_21-21-53.md](logs/2026-12-02_21-21-53.md) — restore the mps-cosmos build (DEPRECATED)
- [2026-12-02_22-06-20.md](logs/2026-12-02_22-06-20.md) — stop the JNI surface from faulting the JVM (DEPRECATED)
- [2026-12-02_23-19-26.md](logs/2026-12-02_23-19-26.md) — bound every caller-supplied count (DEPRECATED)
- [2026-12-10_18-30-15.md](logs/2026-12-10_18-30-15.md) — complete the anvilkit JNI bridge and add the Tyndall calculators
- [2026-12-10_18-38-41.md](logs/2026-12-10_18-38-41.md) — cover the force queue's Java-side replay and generation wrap
- [2026-12-10_19-37-48.md](logs/2026-12-10_19-37-48.md) — clear the solver-contact hook and finish the anvilkit JNI entries
- [2026-12-10_20-10-27.md](logs/2026-12-10_20-10-27.md) — correct the restricted three-body acceleration and frame reparenting
- [2026-12-10_20-30-41.md](logs/2026-12-10_20-30-41.md) — add a Hohmann departure velocity and one finite-burn step
- [2026-12-10_20-43-23.md](logs/2026-12-10_20-43-23.md) — add nozzle back-pressure, Hall thrust, RCS and re-entry heat
- [2026-12-10_21-11-18.md](logs/2026-12-10_21-11-18.md) — compose the burn, RCS, separation, slosh and blast steps
- [2026-12-10_21-19-11.md](logs/2026-12-10_21-19-11.md) — turn the scalar steps into state updates
- [2026-12-10_23-04-54.md](logs/2026-12-10_23-04-54.md) — register live cosmos worlds, check JNI index lengths, and correct the post-Newtonian and Lambert solvers

# Change log

log: 2026-12-01 21:21:33 — restore the acceptance gate: Rust web audit, capability map removed, docs guards retargeted.
log: 2026-12-01 23:08:18 — command 12 reports ERR_UNSUPPORTED instead of applying at the centre of mass, and a link-time guard proves every header-declared symbol exists.
log: 2026-12-02 09:51:56 — fix spherical gravity, 3D Barnes-Hut, rotating-frame integration, backend reporting and shared-memory validation.
log: 2026-12-02 10:30:00 — repair the high-confidence deep-audit findings across the formula, Cosmos, Core FFI, JNI, tooling and documentation boundaries.
log: 2026-12-02 11:20:00 — continue the audit queue with formula consolidation, JNI fixture guards, archive compatibility and P3 surface tests.
log: 2026-12-02 12:00:00 — finish the contract follow-ups: Cosmos references, archive compatibility, JNI coverage and the last external `.hermes` reference.
log: 2026-12-02 21:21:53 — make `mps-cosmos` compile again, clear five clippy blockers and regenerate the headers and metrics.
log: 2026-12-02 22:06:20 — null-guard every by-value JNI pointer so a bad `long` returns `ERR_NULL_POINTER`, and transform the builder in place so the Java handle stops dangling.
log: 2026-12-02 23:19:26 — bound the SPH, Miner's-ratio and Voronoi-seed counts, reject negative JNI counts and length-check `byte[]` voxel entries.
log: 2026-12-03 02:40:32 — route all 440 world-handle accesses and 401 JNI `long world` arguments through one entry point, fix the Kepler RAAN and the 8th-order coefficients, and gate the feature-only ABI, Miri and ASAN in CI.
log: 2026-12-03 12:39:58 — put multibody-joint handles into the per-world live sets so one world refuses a handle minted by another.
log: 2026-12-03 13:14:18 — escape two unescaped braces so mps-web builds again, after tracing the "ring cannot build" blocker to a linker temp path.
log: 2026-12-03 13:21:00 — remove the dead i18n module, the 404 page and eleven stale imports that the blanket `allow(unused)` was hiding.
log: 2026-12-03 15:12:40 — add `world_set_global_tables` and `world_terrain_collider_builder_create` so two worlds can hold different terrain tables without touching the published signatures.
log: 2026-12-03 16:58:21 — compute cross-sector separation in the exact integer lattice and return `COSMOS_FRAME_PRECISION_EXHAUSTED` when the chain cannot resolve it.
log: 2026-12-03 17:20:45 — introduce `Anchored` and migrate the celestial localisation so a source frame cannot be paired with the wrong coordinate.
log: 2026-12-03 17:44:11 — rename `FrameLevel::Star` to `StellarSystem` and reject a barycentre that hangs from anything but a galaxy or sector.
log: 2026-12-03 18:14:22 — add `BeltSpec`/`CometOrbit` so a belt is an orbit family plus a seed and every body is derived on demand.
log: 2026-12-03 18:52:22 — walk both frames up together in `nearest_common_ancestor`, turning cross-frame queries from O(d^2) into O(d).
log: 2026-12-03 19:46:21 — add the storage boundary (decimal micrometres, lattice integers) so a save can carry the upper frames while the runtime stays f64.
log: 2026-12-03 20:17:19 — add `StarSystem::build`/`attach_planet` so the barycentre and the S-type/P-type origin are derived from the stars.
log: 2026-12-03 20:28:58 — add `FrameGraph::validate_structure`, reporting dangling barycentres, displaced stellar systems, stray sectors and level ordering on demand.
log: 2026-12-03 20:35:53 — migrate the remaining source-localisation call sites to `Anchored` so no frame/coordinate pair travels as two arguments.
log: 2026-12-03 20:48:47 — take in the shared `Vec3` include guard, fix the CI audio and audit-permission failures, and regenerate the headers.
log: 2026-12-03 21:10:22 — add six additive C exports for belt sampling and star-system construction.
log: 2026-12-03 21:49:12 — bump the domain archive to v6 so a frame carries an exact anchor beside its f64 origin, through two additive C exports.
log: 2026-12-03 22:45:27 — add a stored `BodyClass` per body, archived as domain format v7 and exposed through two additive C exports.
log: 2026-12-04 00:33:33 — give the whole-world snapshot the same anchor and class sections (world format v7) and route the frame-local write path through `Anchored`.
log: 2026-12-04 00:54:12 — remove the frame and position fields from `FrameLocalState` so the pair cannot be separated, migrating 64 call sites.
log: 2026-12-04 10:09:02 — one path-filtered CI per crate, one `mps-test` folder per crate, and world handles validated through a live-handle registry of never-reused shells.
log: 2026-12-04 14:24:02 — grow `xtask web-audit` to seven checks, correct the documented ABI, drop 46 unreachable Fluent keys and generate `FORMULA_FN_COUNT`.
log: 2026-12-04 16:32:19 — move the world gate into the handle, publish a lock-free pose mirror and schedule the step-end sinks by declared access.
log: 2026-12-04 18:34:37 — add a body shard dimension to the scheduler's access set so disjoint shard writers run at the same time.
log: 2026-12-04 18:46:24 — bump rapier to c43f4574 for the shard split views.
log: 2026-12-05 09:14:03 — bump rapier to e669d9a6 for the particle pipeline and expose 33 additive C exports with 16 mirror tests.
log: 2026-12-06 03:44:22 — bump rapier to a40271a6 for the soft-body pipeline, expose 37 additive C exports, and rebuild every soft body from its rest pose.
log: 2026-12-06 10:43:22 — expose the soft-body pipeline through 37 JNI entries, fix the dense-id mapping that turned soft-body id 0 into -1, and add a Java fixture.
log: 2026-12-06 12:24:55 — split the 3,858-line JNI surface into a crate / purpose / domain tree of 119 files, keeping every entry and crate-root re-export verbatim.
log: 2026-12-06 18:51:43 — fold 31 duplicated numeric helpers into one implementation each without touching any public API or metric.
log: 2026-12-06 19:53:44 — unify both arenas on command protocol v3 with a mandatory host handshake, rejecting and counting what cannot be applied.
log: 2026-12-06 21:07:47 — add the JNI SPH mirror and the Tyndall spectral surface (48 entries), regenerate the metrics, and rewrite both READMEs as summary-first documents.
log: 2026-12-06 22:07:07 — split both arenas into host-mappable 1 GiB segments so one logical arena can pass the 2 GiB `ByteBuffer` ceiling, with eight segment accessors per crate.
log: 2026-12-06 22:22:53 — add the two solar-system lessons with the moon gravity source and Hill-radius JNI entries, plus four replay tests.
log: 2026-12-06 22:37:18 — add the binary-system and hierarchical-triple lessons with their slingshots, plus two replay tests over the JNI surface.
log: 2026-12-06 22:49:11 — expose the deterministic belt sampling through three JNI entries with three contract tests, and add the asteroid-belt lesson.
log: 2026-12-06 23:28:47 — add the chained-slingshot and n-star-ring-preview lessons with two tests that assert the quoted numbers.
log: 2026-12-06 23:53:34 — add the Hou Yi lesson (ten suns, nine arrows, one planet re-evolving) with the test that replays its three phases.
log: 2026-12-07 00:06:02 — extend the Hou Yi lesson with the sqrt(N) circular-speed law and the sqrt(5/k) partial-shooting threshold.
log: 2026-12-07 00:18:12 — mark the nine 2026-12-01 to 2026-12-02 audit-repair logs DEPRECATED behind one written summary and compact the index to one link plus one short title per log, cutting this file from 22.4 kB to 14.8 kB.
log: 2026-12-07 02:06:24 — refuse a nested call on a world gate the thread already holds with ERR_UNSUPPORTED, move all 13 re-entering call sites onto borrow-taking implementations, and stop anvilkit constraint creation from freeing the joint builder twice, no ABI change.
log: 2026-12-07 11:37:49 - move every GPU stage out of the engine into four loadable libraries (mps-gpu-abi contract, mps-gpu dispatcher, mps-wgpu and mps-cuda backends) opened by dlopen at run time, add reason code 10 for a missing library plus the JNI registration entries, and drop the gpu cargo feature from the host and the fork.
log: 2026-12-07 14:30:39 - add the Huawei backends (mps-cann for Ascend NPUs through CANN, mps-opencl for Kirin and any OpenCL device), put both in the dispatcher's candidate order with CANN=5 and OpenCL=6 API codes, and add a device/CPU parity test that proves the whole loadable stack on real hardware.
log: 2026-12-07 19:21:55 - fix the silent-loss and wrong-number defects a three-way audit found: a parented batch inserts every collider, JNI radio ids decode as bit patterns, J3 matches the gradient of its potential, soft-body topology and every enum tag are validated, non-finite scalars no longer cross the C ABI as success, and the acceptance gate stops reporting green when its C compiler or javac is missing.
log: 2026-12-07 20:42:33 - fly a Saturn-V-class three-stage rocket to a 200 km orbit end to end: exact variable-mass dv via scaled thrust on a constant-mass body, staging as world rebuilds, thrust through the arena ring, an asserted ideal/delivered/required dv ledger plus one-coast conservation, and a README section in both languages.
log: 2026-12-07 21:28:52 - replace the single-exponential atmosphere with the US Standard Atmosphere 1976 behind a new additive C export, route both perturbation paths through one model-selecting density entry and guard them against divergence, and re-baseline the launch test and both READMEs.
log: 2026-12-07 22:38:25 - wire the F10.7 solar-activity modulation into the drag path as an off-by-default world switch (bit-identical when unset, 10.38x density for a 70 to 200 sfu swing when set), add the additive C and JNI entries, clear it on restore, and correct the README scale table to the generated metrics.
log: 2026-12-07 23:54:33 - port the four additive entries the fast-interaction branch had and we lacked: batch point forces with ForceAtPointRequest, the four clear-user-force/torque-after-step switches (keeping today's defaults, force true and torque false), rigid_body_set_next_kinematic_rotation and world_collision_event_capacity, all on our own handle guards with the arena, AGENTS.md and the fork untouched.
log: 2026-12-08 00:59:15 - extract the shared-memory arena protocol into a new dependency-free mps-arena crate (header, command ring, segmented layout, hole bookkeeping and wire format with an ArenaSpec for the per-crate numbers), turn rapier::shared_arena into an adapter with the generated header byte-identical, and add world_update_body_poses_behind with a shard-parallel pose writer that is bit-identical to the serial path.
log: 2026-12-08 01:58:31 - move mps-cosmos onto mps-arena so the arena protocol is written once (arena.rs 1270 to 806 lines, no call-site changes in ffi.rs or world.rs), and make the five optional arena regions genuinely optional so mps-core keeps a byte-identical layout while cosmos returns to its pre-migration 2752-byte arena.
log: 2026-12-08 02:45:36 - add mps-unsafe (the sun.misc.Unsafe metadata surface, a new generated mps_unsafe.h and two Java accessor classes that read poses and write the command ring) and move the generated NativeMemory class out of xtask into it.
log: 2026-12-08 12:19:26 - add joint slot publication and a cross-slot frame generation to the shared arena, publish the body-slot base in the header so hosts stop hardcoding 128, and pin the Java accessor's arena magic and version to the Rust constants.
log: 2026-12-08 13:30:24 - switch every workflow cache to registry-only with a main-branch save gate (no target directories, one shared entry for the five crate workflows) and add a scheduled cache-prune job, because per-branch target caching had filled the 10 GB quota.
log: 2026-12-08 14:59:13 - publish body rotation in the hot slot and move the rarely-read per-body fields into an optional cold region (arena version 5, 176-byte header), adopting the field split the fast-interaction branch's new frame writer proved out while keeping our seqlock and frame-generation mechanism.
log: 2026-12-08 15:29:58 - make the cache-prune ref filter accept both spellings of the default branch so a scheduled run cannot delete the caches it exists to keep.
log: 2026-12-08 16:57:35 - publish a per-body changed bit inside the hot slot and the cold record (arena version 6, 144-byte body slot) so a host can skip the bodies whose payload the previous frame already carried.
log: 2026-12-08 20:22:28 - give collider slots and joint records the same changed bit the body slot already had (arena version 7, collider stride 80 to 96, no new joint bytes) and make ArenaSpec state the collider side explicitly instead of inferring it.
log: 2026-12-08 22:08:14 - ship the access-mode bundle (mps-mode-abi contract plus optional mps_arena and mps_unsafe descriptor libraries probed at run time by the host) so a deployment picks classic FFI, arena or Unsafe access by which libraries it ships, with one symbol per mode.
log: 2026-12-09 00:16:59 - make the shared-memory arena strippable behind an on-by-default arena feature with honest ERR_UNSUPPORTED refusals and a probe that requires both the build and the library, cover the parent-driven collider path, and unify the JNI declaration parsers into one canonical list whose guard exposed the one-too-high JNI count (857 to 856).
log: 2026-12-09 09:20:00 - separate the seven Java smoke programs from their native declaration files (MPSNative.java keeps the declarations the export names require, MPSTest.java becomes the entry point), with the CI runner, both READMEs and the guard following.
log: 2026-12-09 11:44:21 - give the mps-test cosmos feature the arena and core dependencies its mirror now needs (ci-cosmos was red) and drop thirteen needless returns from the arena fallbacks (the stripped clippy gate was red), after running every job's own fmt and clippy command instead of a workspace-wide pass.
log: 2026-12-09 14:25:45 - add cosmos body removal and the flight C ABI (eleven entries, deliberately excluding the stability layer and any propellant model) and fitted Mars/Titan/Jupiter atmosphere models whose provenance is stated on every table, with the formula enum excluded from both C headers.
log: 2026-12-09 16:20:00 - publish a cross-slot frame generation and a per-body changed bit in the cosmos arena at layout version 5 without moving an offset, sharing mps_arena's comparison instead of a second one, and make the Java accessor speak v5.
log: 2026-12-09 20:32:58 - close seven open items across physics, fixtures and plumbing (boom-arm anti-torque, per-world planet override, Mars row derived from the model, cosmos arena and fluid pipeline fixtures, single-word ingress publication, content-addressed GPU images) and repair the vendored ``chain_method!`` so the whole-workspace fmt gate passes.
log: 2026-12-09 22:30:00 - add a shared log-linear atmosphere tail table (Earth converted to it, the three planets still empty with sources named), hold the comment-language guard at zero by counting only text outside string literals and repair the ANSI damage it had been counting, and make the arena publisher record-driven so mps-arena can publish a frame behind a vtable, proven byte-identical to the in-tree writer.
log: 2026-12-10 02:18:40 - publish collider and joint records through the loadable library at contract v3 with byte-identical proofs, and use the NASA Glenn Mars curve fits found by a headless-browser search as an independent cross-check (Titan and Jupiter still have no reachable table).
log: 2026-12-10 18:30:15 - complete the anvilkit JNI bridge (nine entries, dense-id failure sentinel, a second destroy that reports instead of freeing twice), add the twenty pure Tyndall calculators to JNI, and stop sensor shape changes and uncleared frame scopes from replaying the previous step.
log: 2026-12-10 18:38:41 - cover the force queue's Java-side replay, a two-thread producer/consumer, the generation counter wrapping past u64::MAX, torque-only against force-only, and a deterministic replay property, and make the copied collider readable so the contact-hook bit can be asserted.
log: 2026-12-10 19:37:48 - clear the solver-contact hook when the Coulomb law is disabled, return u32::MAX from the soft-body anvilkit lookups including the panic fallback, finish the anvilkit and Tyndall JNI entries, and add the formula and force-queue edge tests (TEST_COUNT 2372 to 2439, JNI_METHOD_COUNT 856 to 888).
log: 2026-12-10 20:10:27 - correct the restricted three-body acceleration, keep a frame's declared origin velocity across a reparent, align the explicit perturbations with the force path, feed post-Newtonian terms the relative offset, default the radio wave speed to vacuum c, and expose block density plus altitude and acoustic queries (TEST_COUNT 2439 to 2452, JNI_METHOD_COUNT 888 to 890).
log: 2026-12-10 20:30:41 - add a Hohmann departure velocity, one finite-burn step, altitude gravity, an isothermal cabin leak, a scaled blast impulse, a Saturn ring slab, a disembark velocity, and make radio advance on the simulation clock (TEST_COUNT 2452 to 2464, JNI_METHOD_COUNT 890 to 891).
log: 2026-12-10 20:43:23 - add nozzle back-pressure, power-limited Hall thrust, a tank center of mass, RCS force and torque, one re-entry heat step, stage mass after separation, one slosh step, and a hard-shadow solar panel (TEST_COUNT 2464 to 2472, FORMULA_FN_COUNT 957 to 965).
log: 2026-12-10 21:11:18 - compose nozzle back-pressure into one burn step, scale RCS thrust by the propellant left, move the tank center as propellant is consumed, and add separation delta-v, slosh torque, a lumped re-entry temperature, a ring-occulted solar panel and per-distance blast impulses (TEST_COUNT 2472 to 2480, FORMULA_FN_COUNT 965 to 972).
log: 2026-12-10 21:19:11 - turn those scalars into a burn state, principal-axis kicks, a separation velocity pair, a blast delta-v and a ring-lit area, while a center shift keeps velocity and re-entry keeps mass (TEST_COUNT 2480 to 2488, FORMULA_FN_COUNT 972 to 979).
log: 2026-12-10 23:04:54 - register live cosmos worlds and builders so a second destroy is refused, reject JNI sector and domain indexes that are not exactly 48 or 96 bytes, drop the clamped post-Newtonian copy so the mechanics module uses the integrator one, and make the Lambert solver return None unless the flight time converges (TEST_COUNT 2488 to 2514, FORMULA_FN_COUNT 979 to 978).
log: 2026-12-13 02:05:36 - audit the whole workspace and repair two rounds with eight sub-agents each: the Earth S table layout, builder and built-object double frees, GPU loss classification and backend mapping, scheduler read-read exclusion, recording and cross-validation wiring, arena seqlock ordering and stride hardening, flight double integration and trim inertia, cosmos archive v8, GPU lifecycle and kernel bounds, and the tests that only called an entry point (TEST_COUNT 2572 to 2624).
log: 2026-12-13 08:55:05 - third repair round: fix the documentation site's replay table, library name, per-family counts and translations, trigger the guards on documentation changes and run the metrics, ABI and README gates in CI, give the RapierForce path flight-body ownership and extend the world archive to v9 with flight and radio, register the remaining handle families and add controller, body and joint read-back entries with JNI and Java coverage, add previous-tick mirror interpolation and the JNI diagnostics entries, and verify c907 on an isolated checkout (TEST_COUNT 2624 to 2653).
log: 2026-12-13 11:30:26 - fourth repair round: add the principal-inertia override with cosmos ABI 7, complete the mirror and ingress control plane in JNI, implement the push listeners behind a daemon-attached trampoline, make the fixed-step clamp drop instead of bank, skip static AABB work and per-step topology hashing, cap hail impacts, build anvilkit soft bodies from the collider extents, fix the cosmos domain, sector, frame-group and root-offset edges and the formula phase-change and epsilon family, and cover soft and rigid device parity (TEST_COUNT 2653 to 2698).
log: 2026-12-13 18:57:45 - fifth repair round: expose the flight controller to Java, map Object parameters in the JNI generator so the event listeners can be declared, add one atomic arena descriptor with a publication epoch, tighten JNI count, capacity and handle arguments, document the reserved soft-body entries and the interaction path, add the satellite frame level, and ship the in-browser replay decoder (TEST_COUNT 2698 to 2717).
log: 2026-12-13 20:43:48 - sixth round: add the soft-body GPU adapter policy to the submodule and the host entry, expose the satellite frame constructor through C and JNI with cosmos ABI 8, ship a single-file Java quickstart with a copy-paste recipe, document the parentless collider, and make a stale JNI world destroy report the same code as the C entry (TEST_COUNT 2717 to 2721).
log: 2026-12-14 01:33:33 - Skip drag when the atmospheric center cannot be located and verify that parallel force injection preserves gravity and solar pressure.
log: 2026-12-14 01:54:25 - Correct the zonal gravity gradient and verify J2 and J3 acceleration against analytic values.
log: 2026-12-14 09:25:02 - [Preserve pending kinematic rotation when setting translation and verify both setter orders](logs/2026-12-14_09-25-02.md).
log: 2026-12-14 09:38:52 - [Limit pulsar magnetic torque to the current step while preserving the user torque policy](logs/2026-12-14_09-38-52.md).
log: 2026-12-14 09:56:24 - [Report celestial root position output-copy failures without masking lookup errors](logs/2026-12-14_09-56-24.md).
log: 2026-12-14 10:27:08 - [Use localized central-body geometry for translation-invariant RapierForce eclipse attenuation](logs/2026-12-14_10-27-08.md).
log: 2026-12-14 13:15:24 - [Preserve local positions across large frame translations](logs/2026-12-14_13-15-24.md).
log: 2026-12-14 13:33:57 - [Preserve wake-up choices for queued forces and torques](logs/2026-12-14_13-33-57.md).
log: 2026-12-14 14:46:04 - [Stop ingress resize test writers when the ring is full and shutdown is requested](logs/2026-12-14_14-46-04.md).
log: 2026-12-14 15:22:09 - [Preserve local state when frame reparenting overflows](logs/2026-12-14_15-22-09.md).
log: 2026-12-14 16:29:36 - [Reject overflow in direct frame position queries](logs/2026-12-14_16-29-36.md).
log: 2026-12-14 16:38:44 - [Check same-frame separation for overflow](logs/2026-12-14_16-38-44.md).
log: 2026-12-15 20:10:42 - [Preserve frame-aware force precision, reject invalid integration writebacks, and align JNI construction validation](logs/2026-12-15_20-10-42.md).
log: 2026-12-15 22:57:33 - [Advance integration, archive, host-contract and gravity diagnostics with independent reference evidence](logs/2026-12-15_22-57-33.md).
log: 2026-12-16 10:40:40 - [Close the 10R gravity seam and nested domain-cache lifecycle gaps](logs/2026-12-16_10-40-40.md).
log: 2026-12-16 15:20:43 - [Repair formula, force-queue, frame, JNI and lifecycle contracts through parallel audits and reviewed implementation](logs/2026-12-16_15-20-43.md).
log: 2026-12-16 20:40:13 - [Complete exact domain separation, framed arena authority, velocity rebasing, handle quarantine and JNI ledger checks](logs/2026-12-16_20-40-13.md).
log: 2026-12-16 22:05:09 - [Replace large retired Cosmos shells with compact handle shells and add GPU mirror guards](logs/2026-12-16_22-05-09.md).
log: 2026-12-18 02:55:52 - [Replace the four f32 GPU backends with one f64 Vulkan backend](logs/2026-12-18_02-55-52.md).
log: 2026-12-18 12:01:02 - [Restore Ascend NPU acceleration on the f64 contract with three f32 limbs](logs/2026-12-18_12-01-02.md).
log: 2026-12-19 01:54:52 - [Refresh the mps-web chapters against the current implementation and fold the practical pages into the tutorial group](logs/2026-12-19_01-54-52.md).
log: 2026-12-19 11:10:31 - [Add the scene-baking tutorial page to the docs site](logs/2026-12-19_11-10-31.md).
log: 2026-12-19 11:16:05 - [Split the practical examples chapter into focused tutorial pages and regroup the sidebar](logs/2026-12-19_11-16-05.md).
log: 2026-12-19 14:56:15 - [Add seven tutorial chapters for rigid, soft, weather and space](logs/2026-12-19_14-56-15.md).
log: 2026-12-19 15:59:39 - [Add six tutorial chapters for CCD, tearing, hazards and space](logs/2026-12-19_15-59-39.md).
log: 2026-12-19 18:38:19 - [Add the star-to-black-hole tutorial chapter](logs/2026-12-19_18-38-19.md).
log: 2026-12-19 19:31:43 - [Split the tutorial sidebar into four groups and add four chapters](logs/2026-12-19_19-31-43.md).
log: 2026-12-19 22:10:46 - [Add fifteen chapters and a multi-language code switch](logs/2026-12-19_22-10-46.md).
log: 2026-12-20 03:35:05 - [Give every tutorial four code languages and fix the language switch](logs/2026-12-20_03-35-05.md).
log: 2026-12-20 14:26:41 - [Localize code comments with the site language](logs/2026-12-20_14-26-41.md).
log: 2026-12-20 15:41:50 - [Repair the site language switch and the code language switch](logs/2026-12-20_15-41-50.md).
log: 2026-12-20 18:45:33 - [Port the fast-interaction branch's API into main](logs/2026-12-20_18-45-33.md).
log: 2026-12-20 22:59:41 - [Port the soft-body experiment examples from fast-interaction](logs/2026-12-20_22-59-41.md).
log: 2026-12-21 01:18:09 - [Add the black hole merger and binary neutron star experiment examples](logs/2026-12-21_01-18-09.md).
log: 2026-12-21 02:27:24 - [Write the completed experiments into the tutorial site and add the three-body figure-eight chapter](logs/2026-12-21_02-27-24.md).
log: 2026-12-21 17:11:48 - [Add large rigid-body benchmarks, performance tutorials, and remove Python renderers](logs/2026-12-21_17-11-48.md).
log: 2026-12-23 03:04:01 - [Add classic experiment tutorials and the classic lab example](logs/2026-12-23_03-04-01.md).
log: 2026-12-23 09:16:36 - [Add advanced rotation, fluid laboratory and advanced materials chapters](logs/2026-12-23_09-16-36.md).
log: 2026-12-23 15:13:40 - [Add classic and advanced experiment tutorials and examples](logs/2026-12-23_15-13-40.md).
log: 2026-12-23 19:50:39 - [Add vibration, engineering and everyday mechanics chapters](logs/2026-12-23_19-50-39.md).
log: 2026-12-23 20:25:50 - [Add modern physics, spectroscopy, condensed matter, nuclear and optics chapters](logs/2026-12-23_20-25-50.md).
log: 2026-12-23 20:44:36 - [Add extreme conditions, quantum information, modern optics and frontier facility chapters](logs/2026-12-23_20-44-36.md).
log: 2026-12-23 20:52:55 - [Commit combined advanced, modern and frontier experiment chapters](logs/2026-12-23_20-52-55.md).
log: 2026-12-23 21:31:29 - [Add general applied, quantum foundation and large-facility chapters](logs/2026-12-23_21-31-29.md).
log: 2026-12-24 10:57:09 - [Add advanced-lab supplement chapters from MIT Junior Lab and TeachSpin](logs/2026-12-24_10-57-09.md).
log: 2026-12-24 11:22:35 - [Add forum-sourced tabletop experiments and measurement practice](logs/2026-12-24_11-22-35.md).
log: 2026-12-24 11:53:46 - [Add cross-forum electronics, chemistry, astronomy and physics practicals](logs/2026-12-24_11-53-46.md).
log: 2026-12-24 16:11:53 - [Commit supplement, forum and cross-forum practical experiments](logs/2026-12-24_16-11-53.md).
log: 2026-12-24 21:35:28 - [Add quantum information and nonequilibrium formula modules](logs/2026-12-24_21-35-28.md).
log: 2026-12-24 22:09:00 - [Add cell mechanics and molecular motion formula modules](logs/2026-12-24_22-09-00.md).
log: 2026-12-24 22:55:36 - [Add mps-molecular crate for molecular evolution and rigid-body coupling](logs/2026-12-24_22-55-36.md).
log: 2026-12-25 15:39:13 - [Add Mohr circle, Mohr-Coulomb and area-moment formulas](logs/2026-12-25_15-39-13.md).
log: 2026-12-25 16:10:18 - [Add general chemistry formulas and Faraday constant](logs/2026-12-25_16-10-18.md).
log: 2026-12-25 17:05:13 - [Add balanced reaction catalogue with conditions and stoichiometry helpers](logs/2026-12-25_17-05-13.md).
log: 2026-12-25 17:54:57 - [Add chemistry vessel templates to mps-core](logs/2026-12-25_17-54-57.md).
log: 2026-12-25 18:41:13 - [Add lumped circuit formulas and DC-motor rigid-body coupling](logs/2026-12-25_18-41-13.md).
log: 2026-12-25 19:32:59 - [Add MNA networks, geared/thermal motor, capacitor energy and motor C ABI/JNI](logs/2026-12-25_19-32-59.md).
log: 2026-12-25 20:15:19 - [Add electrochemistry formulas and battery-aware motor circuit](logs/2026-12-25_20-15-19.md).
log: 2026-12-26 08:44:26 - [Commit combined formula, molecular, chemistry, vessel and circuit batch](logs/2026-12-26_08-44-26.md).
